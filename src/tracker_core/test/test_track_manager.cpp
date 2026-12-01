#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "tracker_core/track_manager.hpp"

namespace tracker_core {
namespace {

constexpr double kDt = 0.5;  // s, nuScenes keyframe period (2 Hz)

// Synthetic detection of a car-sized box at (x, y), heading along +x.
Detection make_detection(double x, double y, const std::string& class_name = "car",
                         double score = 0.9) {
  Detection d;
  d.z << x, y, 1.0, 0.0, 4.5, 1.9, 1.6;  // x, y, z, yaw, l, w, h
  d.class_name = class_name;
  d.score = score;
  return d;
}

TEST(TrackManager, NoDetectionsNoTracks) {
  TrackManager tm(TrackManagerParams{});
  for (int frame = 0; frame < 3; ++frame) {
    EXPECT_TRUE(tm.step(frame * kDt, {}).empty());
  }
  EXPECT_TRUE(tm.tracks().empty());
}

TEST(TrackManager, ObjectEntersAndLeaves) {
  const TrackManagerParams params;
  TrackManager tm(params);
  const double vx = 2.0;
  const int first = 3;
  const int last = 10;
  // First frame in which the track must be dead: since_last > max_age.
  const int dead = last + static_cast<int>(params.max_age / kDt) + 1;
  int id = -1;

  for (int frame = 0; frame <= dead; ++frame) {
    SCOPED_TRACE("frame " + std::to_string(frame));
    const double t = frame * kDt;

    std::vector<Detection> dets;
    if (frame >= first && frame <= last) {
      dets.push_back(make_detection(vx * t, 0.0));
    }
    const std::vector<Track> out = tm.step(t, dets);

    if (frame < first) {
      EXPECT_TRUE(tm.tracks().empty());
      EXPECT_TRUE(out.empty());
    } else if (frame == first) {
      EXPECT_TRUE(out.empty());
      ASSERT_EQ(tm.tracks().size(), 1u);
      EXPECT_FALSE(tm.tracks()[0].confirmed);
      id = tm.tracks()[0].id;
    } else if (frame <= last) {
      ASSERT_EQ(out.size(), 1u);
      ASSERT_EQ(tm.tracks().size(), 1u);
      EXPECT_EQ(out[0].id, id);
      EXPECT_TRUE(out[0].confirmed);
      EXPECT_NEAR(out[0].kf.state()(kX), vx * t, 0.5);
    } else {
      const double since_last = (frame - last) * kDt;  // known from the script
      EXPECT_TRUE(out.empty());
      if (since_last <= params.max_age) {
        ASSERT_EQ(tm.tracks().size(), 1u);
        // Coasting tracks are not published: read them from tracks().
        EXPECT_EQ(tm.tracks()[0].id, id);
        EXPECT_DOUBLE_EQ(tm.tracks()[0].time_since_update, since_last);
      } else {
        EXPECT_TRUE(tm.tracks().empty());
      }
    }
  }
  // The loop must have reached the death (whatever max_age is).
  EXPECT_TRUE(tm.tracks().empty());
}

// A detection seen in one frame only is never published, and its tentative
// track dies at the first miss.
TEST(TrackManager, FalsePositiveNeverConfirmed) {
  TrackManager tm(TrackManagerParams{});
  for (int frame = 0; frame < 4; ++frame) {
    SCOPED_TRACE("frame " + std::to_string(frame));
    std::vector<Detection> dets;
    if (frame == 1) {
      dets.push_back(make_detection(5.0, 5.0));
    }
    EXPECT_TRUE(tm.step(frame * kDt, dets).empty());
    EXPECT_EQ(tm.tracks().size(), frame == 1 ? 1u : 0u);
  }
}

// A confirmed track that misses one detection coasts on the prediction and
// keeps its id when the object is detected again.
TEST(TrackManager, MissedDetectionKeepsId) {
  TrackManager tm(TrackManagerParams{});
  const double vx = 2.0;
  const int missed = 5;
  int id = -1;

  for (int frame = 0; frame < 10; ++frame) {
    SCOPED_TRACE("frame " + std::to_string(frame));
    const double t = frame * kDt;
    std::vector<Detection> dets;
    if (frame != missed) {
      dets.push_back(make_detection(vx * t, 0.0));
    }
    const std::vector<Track> out = tm.step(t, dets);

    ASSERT_EQ(tm.tracks().size(), 1u);  // never a second track
    if (frame == 0) {
      EXPECT_TRUE(out.empty());
      id = tm.tracks()[0].id;
    } else if (frame == missed) {
      EXPECT_TRUE(out.empty());  // coasting: not published
      EXPECT_DOUBLE_EQ(tm.tracks()[0].time_since_update, kDt);
    } else {
      ASSERT_EQ(out.size(), 1u);
      EXPECT_EQ(out[0].id, id);
    }
  }
}

// A detection is never associated with a track of another class, even at
// the same position.
TEST(TrackManager, ClassesAreNotMixed) {
  TrackManager tm(TrackManagerParams{});
  tm.step(0.0, {make_detection(0.0, 0.0, "car")});
  const std::vector<Track> confirmed = tm.step(kDt, {make_detection(0.0, 0.0, "car")});
  ASSERT_EQ(confirmed.size(), 1u);
  const int car_id = confirmed[0].id;

  // A pedestrian exactly where the car is: it must get its own new track.
  const std::vector<Track> out = tm.step(2 * kDt, {make_detection(0.0, 0.0, "pedestrian")});
  EXPECT_TRUE(out.empty());  // the car coasts, the pedestrian is tentative
  ASSERT_EQ(tm.tracks().size(), 2u);
  for (const Track& t : tm.tracks()) {
    if (t.id == car_id) {
      EXPECT_EQ(t.class_name, "car");
      EXPECT_DOUBLE_EQ(t.time_since_update, kDt);  // not updated
    } else {
      EXPECT_EQ(t.class_name, "pedestrian");
      EXPECT_EQ(t.hits, 1);
      EXPECT_FALSE(t.confirmed);
    }
  }
}

// Two cars on opposite lanes (1.5 m apart) pass each other: each id must
// stay on its own car. Checked through the lane (y) of the track with each id.
TEST(TrackManager, TwoObjectsCrossing) {
  TrackManager tm(TrackManagerParams{});
  const double v = 2.0;      // m/s, A goes towards +x, B towards -x
  const double y_a = 0.0;
  const double y_b = 1.5;
  const double x_b0 = 20.0;  // they meet at x = 10, t = 5 s (frame 10)
  int id_a = -1;
  int id_b = -1;

  for (int frame = 0; frame <= 20; ++frame) {
    SCOPED_TRACE("frame " + std::to_string(frame));
    const double t = frame * kDt;
    const std::vector<Track> out =
        tm.step(t, {make_detection(v * t, y_a), make_detection(x_b0 - v * t, y_b)});
    if (frame == 0) {
      continue;  // both tentative
    }
    ASSERT_EQ(out.size(), 2u);
    if (frame == 1) {
      const bool first_is_a = std::abs(out[0].kf.state()(kY) - y_a) < 0.5;
      id_a = first_is_a ? out[0].id : out[1].id;
      id_b = first_is_a ? out[1].id : out[0].id;
      ASSERT_NE(id_a, id_b);
    }
    for (const Track& track : out) {
      ASSERT_TRUE(track.id == id_a || track.id == id_b) << "new id " << track.id;
      const double expected_y = track.id == id_a ? y_a : y_b;
      EXPECT_NEAR(track.kf.state()(kY), expected_y, 0.5) << "id " << track.id;
    }
  }
}

// Going back in time (scene restart) deletes every track; the new tracks
// get new ids, never reused.
TEST(TrackManager, NegativeDtResets) {
  TrackManager tm(TrackManagerParams{});
  int old_id = -1;
  for (int frame = 0; frame < 3; ++frame) {
    const std::vector<Track> out = tm.step(frame * kDt, {make_detection(0.0, 0.0)});
    if (!out.empty()) {
      old_id = out[0].id;
    }
  }
  ASSERT_NE(old_id, -1);

  // Restart from t = 0: the old track is gone, the detection gives birth to
  // a new tentative track.
  EXPECT_TRUE(tm.step(0.0, {make_detection(0.0, 0.0)}).empty());
  ASSERT_EQ(tm.tracks().size(), 1u);
  EXPECT_FALSE(tm.tracks()[0].confirmed);
  EXPECT_NE(tm.tracks()[0].id, old_id);

  const std::vector<Track> out = tm.step(kDt, {make_detection(0.0, 0.0)});
  ASSERT_EQ(out.size(), 1u);
  EXPECT_GT(out[0].id, old_id);
}

// Velocity is never measured: the tracker must estimate it from the
// positions (the Kalman filter inside the track management).
TEST(TrackManager, VelocityEstimated) {
  TrackManager tm(TrackManagerParams{});
  const double vx = 3.0;
  const double vy = -1.0;  // 1.58 m per frame, inside the gate
  std::vector<Track> out;
  for (int frame = 0; frame < 15; ++frame) {
    const double t = frame * kDt;
    out = tm.step(t, {make_detection(vx * t, vy * t)});
  }
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].kf.state()(kVx), vx, 0.1);
  EXPECT_NEAR(out[0].kf.state()(kVy), vy, 0.1);
}

// A newborn track has zero velocity, so its second detection must lie within
// max_distance of the first one: the fastest object that can be confirmed
// moves max_distance / dt (10 m/s with the defaults, city traffic).
std::vector<Track> run_straight(const TrackManagerParams& params, double vx, int frames) {
  TrackManager tm(params);
  std::vector<Track> out;
  for (int frame = 0; frame < frames; ++frame) {
    const double t = frame * kDt;
    out = tm.step(t, {make_detection(vx * t, 0.0)});
  }
  return out;
}

TEST(TrackManager, FastObjectIsConfirmed) {
  const TrackManagerParams params;
  const double vx = 0.9 * params.max_distance / kDt;  // just below the limit
  const std::vector<Track> out = run_straight(params, vx, 5);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].id, 0);  // one track for the whole run, never re-born
}

// KNOWN LIMITATION (documented, not a bug): above max_distance / dt a new
// tentative track is born every frame and the object is never confirmed.
TEST(TrackManager, TooFastObjectIsNeverConfirmed) {
  const TrackManagerParams params;
  const double vx = 1.2 * params.max_distance / kDt;
  EXPECT_TRUE(run_straight(params, vx, 5).empty());
}

}  // namespace
}  // namespace tracker_core
