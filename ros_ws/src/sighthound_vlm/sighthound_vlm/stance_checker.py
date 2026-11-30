"""Asks a vision-language model the stance of ladders whose shape left it unknown, and publishes
its answers for ladder_index (/ladders/vlm_stance), which takes them only for such ladders.

Each crop comes from a view of ladder_localizer (/ladders/crops). A ladder is asked about once
its local fit has min_views views or more and still no stance, at most max_asks times, and the
run at most max_requests times; an answer counts at min_confidence or more. 'standing' and
'leaning' are upright. The model is the local server's or OpenAI's (provider). Every request and
reply is logged beside its crop, in a folder per run, so a run can be replayed without the
network.
Python because it is a client of model servers and APIs (see the package README).

    ros2 launch sighthound_vlm vlm.launch.py use_sim_time:=true
"""

from __future__ import annotations

import json
import threading
import time
import traceback
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sighthound_msgs.msg import Ladder, LadderArray, LadderCrop

from sighthound_vlm.vlm_client import PROMPT, PROVIDERS, Answer, VlmError, accepts, ask

#: The model's stances as /ladders has them.
STANCE_OF = {
    'standing': Ladder.STANCE_UPRIGHT,
    'leaning': Ladder.STANCE_UPRIGHT,
    'lying': Ladder.STANCE_LYING,
}


class StanceChecker(Node):
    """Asks the model about the crops of ladders the shape could not tell, one at a time.

    Raises:
        ValueError: If the provider is unknown, base_url not an http or https URL, an online
            provider has no key file, or a limit is out of range.
    """

    def __init__(self) -> None:
        super().__init__('stance_checker')
        self._provider = self.declare_parameter('provider', 'openai').value
        self._base_url = self.declare_parameter('base_url', 'https://api.openai.com/v1').value
        self._model = self.declare_parameter('model', 'gpt-6-luna').value
        key_file = self.declare_parameter(
            'api_key_file', '~/api_keys/openai_sighthound_1.key'
        ).value
        self._timeout_s = float(self.declare_parameter('timeout_s', 30.0).value)
        self._max_tokens = int(self.declare_parameter('max_tokens', 1024).value)
        self._min_views = int(self.declare_parameter('min_views', 2).value)
        self._max_asks = int(self.declare_parameter('max_asks', 3).value)
        self._max_requests = int(self.declare_parameter('max_requests', 100).value)
        self._min_confidence = float(self.declare_parameter('min_confidence', 0.8).value)
        self._log_dir = Path(self.declare_parameter('log_dir', '/sighthound/data/vlm').value)
        if self._provider not in PROVIDERS:
            raise ValueError(f'provider must be local or openai, not {self._provider!r}')
        if not self._base_url.startswith(('http://', 'https://')):
            raise ValueError(f'base_url must be an http or https URL, not {self._base_url!r}')
        if self._provider != 'local' and not key_file:
            raise ValueError(f'provider {self._provider} needs api_key_file')
        if (
            self._timeout_s <= 0.0
            or self._max_tokens < 1
            or self._max_asks < 1
            or self._max_requests < 1
            or not 0.0 <= self._min_confidence <= 1.0
        ):
            raise ValueError(
                'timeout_s and max_tokens must be positive, max_asks and '
                'max_requests at least 1, min_confidence from 0 to 1'
            )
        # The key stays in memory only: never logged, never in a URL.
        self._api_key = Path(key_file).expanduser().read_text().strip() if key_file else None
        self._requests = 0
        # One folder per run: ladder ids restart at L1 every run, so a shared folder would
        # overwrite the last run's replay log.
        self._run_dir = self._log_dir / time.strftime('%Y%m%d_%H%M%S')
        self._run_dir.mkdir(parents=True, exist_ok=True)
        self._bridge = CvBridge()
        #: The newest /ladders, by id.
        self._ladders: dict[str, Ladder] = {}
        #: Guards _answers, _asks and _pending, which the worker thread changes too.
        self._lock = threading.Lock()
        self._answers: dict[str, Ladder] = {}
        self._asks: dict[str, int] = {}
        self._pending: set[str] = set()
        #: One request at a time: the model server answers one at a time anyway.
        self._pool = ThreadPoolExecutor(max_workers=1)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._answers_pub = self.create_publisher(
            LadderArray,
            self.declare_parameter('answers_topic', '/ladders/vlm_stance').value,
            latched,
        )
        self.create_subscription(
            LadderArray,
            self.declare_parameter('ladders_topic', '/ladders').value,
            self._on_ladders,
            latched,
        )
        self.create_subscription(
            LadderCrop,
            self.declare_parameter('crops_topic', '/ladders/crops').value,
            self._on_crop,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )

    def destroy_node(self) -> None:
        """Wait for the request in flight, drop the queued ones, then destroy the node."""
        self._pool.shutdown(wait=True, cancel_futures=True)
        super().destroy_node()

    def _on_ladders(self, ladders: LadderArray) -> None:
        self._ladders = {ladder.id: ladder for ladder in ladders.ladders}

    def _on_crop(self, crop: LadderCrop) -> None:
        """Queue a question about a crop when its ladder needs one."""
        ladder = self._ladders.get(crop.ladder_id)
        if crop.stance != Ladder.STANCE_UNKNOWN or crop.views < self._min_views:
            return  # The shape has decided, or will with another view.
        if ladder is not None and ladder.stance != Ladder.STANCE_UNKNOWN:
            return
        with self._lock:
            asked = self._asks.get(crop.ladder_id, 0)
            if (
                crop.ladder_id in self._pending
                or crop.ladder_id in self._answers
                or asked >= self._max_asks
                or self._requests >= self._max_requests
            ):
                return
            self._pending.add(crop.ladder_id)
            self._asks[crop.ladder_id] = asked + 1
            self._requests += 1
        image = self._bridge.imgmsg_to_cv2(crop.image, 'bgr8')
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            with self._lock:
                self._pending.discard(crop.ladder_id)
            self.get_logger().warn(f'Crop of {crop.ladder_id} could not be encoded')
            return
        name = f'{crop.ladder_id}-{asked + 1}'
        stamp = {'sec': crop.header.stamp.sec, 'nanosec': crop.header.stamp.nanosec}
        self._pool.submit(self._ask, crop.ladder_id, crop.camera, stamp, jpeg.tobytes(), name)

    def _ask(self, ladder_id: str, camera: str, stamp: dict, jpeg: bytes, name: str) -> None:
        """Ask the model about one crop (on the worker thread), log it and publish an answer.

        Any failure is logged and frees the ladder to be asked again: an exception here would
        otherwise end in a future nobody reads, with the ladder pending for good.
        """
        try:
            self._ask_and_log(ladder_id, camera, stamp, jpeg, name)
        except Exception:  # noqa: BLE001 (a worker thread must keep running; logged with its trace)
            self.get_logger().error(f'Stance of {ladder_id} not asked:\n{traceback.format_exc()}')
        finally:
            with self._lock:
                self._pending.discard(ladder_id)

    def _ask_and_log(
        self, ladder_id: str, camera: str, stamp: dict, jpeg: bytes, name: str
    ) -> None:
        started = time.monotonic()
        answer: Answer | None = None
        error = ''
        try:
            answer = ask(
                self._base_url,
                self._model,
                jpeg,
                timeout_s=self._timeout_s,
                api_key=self._api_key,
                provider=self._provider,
                max_tokens=self._max_tokens,
            )
        except VlmError as err:
            error = str(err)
            self.get_logger().warn(f'Stance of {ladder_id} not asked: {error}')
        accepted = answer is not None and accepts(answer, self._min_confidence)
        (self._run_dir / f'{name}.jpg').write_bytes(jpeg)
        (self._run_dir / f'{name}.json').write_text(
            json.dumps(
                {
                    'ladder_id': ladder_id,
                    'camera': camera,
                    'stamp': stamp,
                    'crop': f'{name}.jpg',
                    'provider': self._provider,
                    'base_url': self._base_url,
                    'model': self._model,
                    'prompt': PROMPT,
                    'temperature': 0 if self._provider == 'local' else None,
                    'reply': answer.raw if answer else None,
                    'stance': answer.stance if answer else None,
                    'confidence': answer.confidence if answer else None,
                    'accepted': accepted,
                    'error': error,
                    'seconds': round(time.monotonic() - started, 2),
                },
                indent=2,
            )
        )
        with self._lock:
            if accepted:
                verdict = Ladder(
                    id=ladder_id,
                    stance=STANCE_OF[answer.stance],
                    stance_confidence=float(answer.confidence),
                    stance_source=Ladder.STANCE_FROM_VLM,
                )
                self._answers[ladder_id] = verdict
            answers = list(self._answers.values())
        if accepted:
            self.get_logger().info(
                f'{ladder_id}: the model says {answer.stance} ({answer.confidence:.2f})'
            )
            out = LadderArray(ladders=answers)
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'map'
            self._answers_pub.publish(out)
        elif answer is not None:
            self.get_logger().info(
                f'{ladder_id}: no answer taken ({answer.stance or "unparsed"}, '
                f'{answer.confidence:.2f})'
            )


def main() -> None:
    """Run the stance checker until shut down."""
    rclpy.init()
    node = StanceChecker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
