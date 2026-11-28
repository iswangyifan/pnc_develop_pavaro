"""Shared paths and case I/O. Cases live in the repo, one file per case under cases/ so parallel
additions do not conflict on merge; bags, results and index.html stay local under bags/scenario_lib."""
import glob
import json
import os

SKILL_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
SKILLS = os.path.dirname(SKILL_DIR)
PNC = os.environ.get('PNC_ROOT') or os.path.dirname(SKILLS)
CONTAINER = os.environ.get('PNC_CONTAINER', 'x86_dev_pnc_container')
CASES_DIR = os.path.join(SKILL_DIR, 'cases')
CATEGORIES = os.path.join(SKILL_DIR, 'categories.json')
WORK = os.path.join(PNC, 'bags/scenario_lib')
RESULTS = os.path.join(WORK, 'results')
LOG_DIR = os.path.join(PNC, 'output/acu-linux-x86_64/debug/pnc/log')
READER = os.path.join(SKILLS, 'ebag-reader/scripts/ebag-reader')
FETCH_ISSUE = os.path.join(SKILLS, 'pingcode-bag-download/fetch_issue.py')


def case_path(case_id):
    return os.path.join(CASES_DIR, case_id + '.json')


def load_cases():
    """All cases, oldest bag first."""
    cases = []
    for p in glob.glob(os.path.join(CASES_DIR, '*.json')):
        with open(p) as f:
            cases.append(json.load(f))
    return sorted(cases, key=lambda c: (c.get('bag_start') or '', c['id']))


def load_categories():
    with open(CATEGORIES) as f:
        return json.load(f)['categories']


def save_case(case):
    with open(case_path(case['id']), 'w') as f:
        json.dump(case, f, ensure_ascii=False, indent=1)
        f.write('\n')
