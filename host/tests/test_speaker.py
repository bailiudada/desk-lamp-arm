import time
import unittest
from unittest.mock import patch

from lamp_host.voice.speaker import WindowsSpeaker


class SpeakerTests(unittest.TestCase):
    @patch.object(WindowsSpeaker, "synthesize", return_value=b"local wav")
    @patch("lamp_host.voice.speaker._cosyvoice_wav", return_value=b"cloud wav")
    def test_cloud_voice_and_local_fallback(self, cloud, local):
        speaker = WindowsSpeaker(natural=True)
        self.assertEqual(speaker._prepare_audio("开灯", None), b"cloud wav")
        self.assertEqual(speaker.last_source, "cosyvoice")
        local.assert_not_called()

        cloud.side_effect = OSError("offline")
        speaker = WindowsSpeaker(natural=True)
        self.assertEqual(speaker._prepare_audio("开灯", None), b"local wav")
        self.assertEqual(speaker.last_source, "windows")
        local.assert_called_once_with("开灯")

    @patch.object(WindowsSpeaker, "synthesize", return_value=b"local wav")
    @patch("lamp_host.voice.speaker._cosyvoice_wav")
    def test_deadline_and_offline_skip_cloud(self, cloud, local):
        self.assertEqual(WindowsSpeaker(natural=True)._prepare_audio("开灯", time.monotonic() - 1),
                         b"local wav")
        self.assertEqual(WindowsSpeaker()._prepare_audio("开灯", None), b"local wav")
        cloud.assert_not_called()
