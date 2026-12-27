import json
import os
import shutil
import subprocess
import unittest

HARNESS = os.path.join(os.path.dirname(os.path.realpath(__file__)), "frontend_harness.js")
NODE = shutil.which("node")

HEAD = 100.0  # Far from any controller position used below


def controller(x, move=False, trigger=False, a=False, b=False, id="controller"):
    """Right VR controller at `x`, or without a pose if `x` is None."""
    return {"id": id, "x": x, "buttons": [trigger, move, False, False, a, b]}


def hand(x):
    """Tracked right hand: has a pose, but no buttons."""
    return {"id": "hand", "x": x}


def frame(*sources, **kwargs):
    return dict({"head": HEAD, "sources": sources}, **kwargs)


def run_page(*frames):
    """Return the message index.html sends for each frame, or None if it sends none."""
    result = subprocess.run(
        [NODE, HARNESS],
        input=json.dumps(frames),
        stdout=subprocess.PIPE,
        encoding="utf-8",
        timeout=60,
        check=True,
    )
    return json.loads(result.stdout)


@unittest.skipIf(NODE is None and not os.environ.get("CI"), "Node.js is not installed")
class TestFrontendTracking(unittest.TestCase):
    # Two frames: released, then pressed
    HOLDING = (frame(controller(1.0)), frame(controller(1.0, move=True)))

    def assertStopped(self, message):
        self.assertFalse(message["move"])
        self.assertEqual(message["device"], "VR")
        self.assertNotEqual(message["position"]["x"], HEAD)

    def assertMoving(self, message, x):
        self.assertTrue(message["move"])
        self.assertEqual(message["position"]["x"], x)

    def test_hold_to_move(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(1.1, move=True)),
            frame(controller(1.2)),
            frame(controller(1.3, move=True))
        )
        self.assertEqual([m["move"] for m in messages], [False, True, True, False, True])
        self.assertEqual(
            [m["position"]["x"] for m in messages], [1.0, 1.0, 1.1, 1.2, 1.3]
        )

    def test_phone_uses_viewer_pose(self):
        touch = {"id": "touch", "x": 1.0, "handedness": "none", "targetRayMode": "screen"}
        messages = run_page(
            frame(head=0.1),
            frame(touch, head=0.2, phoneMove=True),
            frame(head=0.3),
        )
        self.assertEqual([m["move"] for m in messages], [False, True, False])
        self.assertEqual([m["position"]["x"] for m in messages], [0.1, 0.2, 0.3])
        self.assertEqual({m["device"] for m in messages}, {"Phone"})

    def test_tracking_lost_stops_motion(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(None, move=True)),
            frame(controller(None, move=True), head=HEAD + 0.1)
        )
        self.assertMoving(messages[1], 1.0)
        for message in messages[2:]:
            self.assertStopped(message)
            self.assertEqual(message["position"]["x"], 1.0)

    def test_motion_resumes_only_after_release(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(None, move=True)),
            frame(controller(1.5, move=True)),
            frame(controller(1.6, move=True)),
            frame(controller(1.7)),
            frame(controller(1.8, move=True))
        )
        for message in messages[2:6]:
            self.assertStopped(message)
        self.assertMoving(messages[6], 1.8)

    def test_press_while_lost_does_not_count(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(None)),
            frame(controller(None, move=True)),
            frame(controller(1.5, move=True)),
            frame(controller(1.6, move=True))
        )
        for message in messages[2:]:
            self.assertStopped(message)

    def test_button_reported_up_while_lost_does_not_count(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(None)),
            frame(controller(1.5, move=True)),
            frame(controller(1.6, move=True))
        )
        for message in messages[2:]:
            self.assertStopped(message)

    def test_loss_too_short_to_be_sent_still_needs_release(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(None, move=True), dt=5),
            frame(controller(1.5, move=True)),
            frame(controller(1.6, move=True))
        )
        self.assertIsNone(messages[2])
        for message in messages[3:]:
            self.assertStopped(message)

    def test_controller_disconnected(self):
        messages = run_page(
            frame(controller(1.0)),
            frame(controller(1.0, trigger=True)),
            frame(controller(1.0, move=True, a=True, b=True)),
            frame(),
            frame(controller(1.5, move=True, id="reconnected")),
            frame(controller(1.6, move=True, id="reconnected"))
        )
        self.assertMoving(messages[2], 1.0)
        for message in messages[3:]:
            self.assertStopped(message)
            self.assertEqual(message["gripper"], "close")
        self.assertFalse(messages[3]["reservedButtonA"])
        self.assertFalse(messages[3]["reservedButtonB"])

    def test_system_menu_hides_controller(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(1.0, move=True), blurred=True),
            frame(controller(1.0, move=True), blurred=True, head=HEAD + 0.1),
            frame(controller(1.5, move=True)),
            frame(controller(1.6)),
            frame(controller(1.7, move=True))
        )
        for message in messages[2:6]:
            self.assertStopped(message)
        self.assertMoving(messages[6], 1.7)

    def test_hand_takes_over(self):
        messages = run_page(
            *self.HOLDING,
            frame(hand(2.0)),
            frame(hand(2.1)),
            frame(controller(1.5, move=True, id="reconnected")),
            frame(controller(1.6, move=True, id="reconnected"))
        )
        for message in messages[2:]:
            self.assertStopped(message)

    def test_button_held_from_the_start(self):
        messages = run_page(
            frame(controller(1.0, move=True)),
            frame(controller(1.1, move=True)),
            frame(controller(1.2)),
            frame(controller(1.3, move=True)),
        )
        for message in messages[:3]:
            self.assertStopped(message)
        self.assertMoving(messages[3], 1.3)

    def test_session_restarted_while_held(self):
        messages = run_page(
            *self.HOLDING,
            frame(controller(1.5, move=True), restart=True),
            frame(controller(1.6, move=True)),
            frame(controller(1.7)),
            frame(controller(1.8, move=True))
        )
        for message in messages[2:5]:
            self.assertStopped(message)
        self.assertMoving(messages[5], 1.8)

    def test_nothing_sent_before_first_controller_pose(self):
        messages = run_page(
            frame(controller(None)),
            frame(controller(1.0)),
            # The last pose of an ended session must not be reused either
            frame(controller(None), restart=True)
        )
        self.assertIsNone(messages[0])
        self.assertStopped(messages[1])
        self.assertIsNone(messages[2])


if __name__ == "__main__":
    unittest.main()
