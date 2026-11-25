"""Shared paths for the skill scripts. Override with env PNC_ROOT / PNC_CONTAINER."""
import os

SKILLS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PNC = os.environ.get('PNC_ROOT') or os.path.dirname(SKILLS)
CONTAINER = os.environ.get('PNC_CONTAINER', 'x86_dev_pnc_container')
OUT = os.path.join(PNC, 'output/acu-linux-x86_64/debug/pnc')
LOG_DIR = os.path.join(OUT, 'log')
READER = os.path.join(SKILLS, 'ebag-reader/scripts/ebag-reader')
PINGCODE_API = os.path.join(SKILLS, 'pingcode-skill/pingcode_api.py')
FETCH_ISSUE = os.path.join(SKILLS, 'pingcode-bag-download/fetch_issue.py')
STEER_RATIO = 24.85  # tractor_config.steer_ratio
