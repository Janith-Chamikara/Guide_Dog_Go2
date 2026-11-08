"""
Speaks text on this computer's speakers with Google TTS (gTTS).

  /speak     guide_dog_interfaces/srv/Speak  returns once the phrase has played
  /announce  std_msgs/String  status lines from host mode

gTTS needs internet and sends the text to Google. The parameter play:=false
makes it silent (headless runs).
"""

import os
import subprocess
import tempfile

from gtts import gTTS
from guide_dog_interfaces.srv import Speak
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TTSNode(Node):

    def __init__(self):
        super().__init__('tts_node')
        self.play = self.declare_parameter('play', True).value
        self.create_service(Speak, '/speak', self.speak_callback)
        self.create_subscription(String, '/announce', lambda msg: self.say(msg.data), 1)
        self.get_logger().info("TTS ready on '/speak' and '/announce'")

    def say(self, text):
        self.get_logger().info(f"Speaking: '{text}'")
        try:
            with tempfile.TemporaryDirectory() as tmp:
                mp3 = os.path.join(tmp, 'speech.mp3')
                gTTS(text=text, lang='en', timeout=10).save(mp3)
                if self.play:
                    subprocess.run(['pw-play', mp3], check=True)
            return True
        except Exception as e:
            self.get_logger().error(f'TTS failed: {e}')
            return False

    def speak_callback(self, request, response):
        response.success = self.say(request.text)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TTSNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
