import json
import sys
import tempfile
import unittest
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch

import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from playground_bfs import RAILS, load_level, solve
from playground_editor import Editor, edit, hit, point
from playground_robots import Session
from playground_ui import prepare


class EditorTests(unittest.TestCase):
    def test_qt_receiver_was_destroyed(self):
        with patch.object(cv2,"namedWindow"), patch.object(cv2,"setMouseCallback"), \
                patch.object(cv2,"imshow"), patch.object(cv2,"destroyWindow") as destroy, \
                patch.object(cv2,"getWindowProperty",side_effect=cv2.error("NULL guiReceiver")), \
                patch.object(cv2,"waitKey",return_value=-1):
            self.assertIsNone(edit(load_level(None,1)))
            destroy.assert_not_called()

    def test_limit_returns_same_layout_to_editor(self):
        level = load_level(None,1)
        args = SimpleNamespace(headless=False, max_states=1)
        with patch.object(cv2,"namedWindow"), patch.object(cv2,"imshow"), \
                patch.object(cv2,"getWindowProperty",return_value=1), \
                patch.object(cv2,"waitKey",return_value=-1), patch.object(cv2,"destroyWindow"), \
                patch("playground_editor.edit",return_value=None) as editor:
            self.assertIsNone(prepare("test", level, args))
            self.assertEqual(editor.call_args.args[0], level)
            self.assertIn("limit",editor.call_args.args[1])

    def test_hit_map(self):
        self.assertEqual({hit(*point(p)) for p in RAILS}, RAILS)
        self.assertIsNone(hit(*point((1,1))))

    def test_edit_save_reload_and_replay(self):
        with tempfile.TemporaryDirectory() as folder:
            e = Editor(load_level(None,None), Path(folder))
            e.command("C")
            e.mouse(cv2.EVENT_LBUTTONDOWN,*point((2,4)),0)
            e.command("ENTER")
            self.assertIsNone(e.result)
            e.mouse(cv2.EVENT_RBUTTONDOWN,*point((2,3)),0)
            e.mouse(cv2.EVENT_LBUTTONDOWN,*point((2,5)),cv2.EVENT_FLAG_SHIFTKEY)
            e.command("S")
            saved = json.loads(next(Path(folder).glob("*.json")).read_text())
            self.assertEqual(set(saved), {"bot", "boxes", "goals"})
            e.command("C")
            e.command("L")
            e.mouse(cv2.EVENT_LBUTTONDOWN,800,550,0)
            self.assertEqual(e.result.bot,(2,5))
            self.assertEqual(e.result.boxes,{(2,4)})
            self.assertEqual(e.result.goals,{(2,3)})
            session = Session(e.result,solve(e.result),1)
            for _ in range(30):
                session.advance()
                if session.result:
                    break
            self.assertEqual(session.result,"SOLVED")

    def test_bot_click_toggle_and_undo(self):
        l = load_level(None,None)
        e = Editor(l)
        e.mouse(cv2.EVENT_LBUTTONDOWN,*point(l.bot),0)
        self.assertEqual(e.validate(),l)
        p = next(iter(l.boxes))
        e.mouse(cv2.EVENT_LBUTTONDOWN,*point(p),0)
        self.assertNotIn(p,e.boxes)
        e.command("Z")
        self.assertEqual(e.validate(),l)

    def test_window_cancel_and_enter(self):
        l = load_level(None,1)
        with patch.object(cv2,"namedWindow"), patch.object(cv2,"setMouseCallback"), \
                patch.object(cv2,"imshow"), patch.object(cv2,"destroyWindow"), \
                patch.object(cv2,"getWindowProperty",return_value=1), \
                patch.object(cv2,"waitKey",side_effect=[27,13]):
            self.assertIsNone(edit(l))
            self.assertEqual(edit(l),l)


if __name__ == "__main__":
    unittest.main()
