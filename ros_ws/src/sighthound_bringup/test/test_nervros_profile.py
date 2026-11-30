"""The NervROS profile agrees with the stack's ROS domain and never reaches motion."""

import fnmatch
import re
import tomllib
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[2]
PROFILE = tomllib.loads((PACKAGE / 'config' / 'nervros' / 'nervros.toml').read_text())
#: Where only the adapter, the executor and the vendor's controller take motion commands.
MOTION = [
    '/cmd_vel',
    '/cmd_vel_nav',
    '/api/sport/request',
    '/adapter/set_posture',
    '/nervros_executor/execute_mission',
]


def env_domains() -> dict[str, str]:
    """Return ROS_DOMAIN_ID of each .env file of the repository and of compose.yaml's default."""
    found = {}
    for env in sorted(ROOT.glob('.env.*')):
        found[env.name] = re.search(r'^ROS_DOMAIN_ID=(\d+)', env.read_text(), re.M).group(1)
    compose = (ROOT / 'compose.yaml').read_text()
    found['compose.yaml'] = re.search(r'ROS_DOMAIN_ID: \$\{ROS_DOMAIN_ID:-(\d+)\}', compose).group(
        1
    )
    return found


def test_the_profile_is_on_the_domain_of_every_run_path() -> None:
    domains = env_domains()
    assert domains
    assert set(domains.values()) == {str(PROFILE['ros']['domain_id'])}, domains


def test_the_agent_cannot_publish_or_set_parameters() -> None:
    assert not PROFILE['ros_tools'].get('publish')
    assert not PROFILE['ros_tools'].get('param_set')


def test_no_service_or_action_pattern_reaches_motion() -> None:
    patterns = PROFILE['ros_tools'].get('service_call', []) + PROFILE['ros_tools'].get(
        'action_send', []
    )
    reached = [m for m in MOTION for p in patterns if fnmatch.fnmatchcase(m, p)]
    assert reached == []
