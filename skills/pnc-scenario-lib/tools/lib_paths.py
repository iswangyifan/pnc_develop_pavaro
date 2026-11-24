"""Shared paths. cases.json lives in the repo; bags, results and index.html stay local under bags/scenario_lib."""
import os

SKILL_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
SKILLS = os.path.dirname(SKILL_DIR)
PNC = os.environ.get('PNC_ROOT') or os.path.dirname(SKILLS)
CONTAINER = os.environ.get('PNC_CONTAINER', 'x86_dev_pnc_container')
CASES = os.path.join(SKILL_DIR, 'cases.json')
WORK = os.path.join(PNC, 'bags/scenario_lib')
RESULTS = os.path.join(WORK, 'results')
LOG_DIR = os.path.join(PNC, 'output/acu-linux-x86_64/debug/pnc/log')
READER = os.path.join(SKILLS, 'ebag-reader/scripts/ebag-reader')
FETCH_ISSUE = os.path.join(SKILLS, 'pingcode-bag-download/fetch_issue.py')
