from html.parser import HTMLParser
import re
import subprocess
import sys
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import reviewer


class AnchorCheck(HTMLParser):
    def __init__(self):
        super().__init__()
        self.identifiers = []
        self.targets = set()

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if 'id' in attrs:
            self.identifiers.append(attrs['id'])
        if attrs.get('href','').startswith('#'):
            self.targets.add(attrs['href'][1:])


class Reviewer(unittest.TestCase):
    def test_guide(self):
        page = reviewer.render()
        self.assertEqual(page, (ROOT/'docs/reviewer.html').read_text())
        self.assertEqual(page.count('<code>raw_data/'), 25)
        self.assertEqual(page.count('<code>cleaned_data/'), 6)
        for row in reviewer.rows('recordings'):
            path = row['recording']
            self.assertIn(f'<code>results/{path}/</code>', page)
            self.assertEqual(f'<code>cleaned_data/{path}/</code>' in page, row['prepared_inputs']=='yes')
        links = AnchorCheck()
        links.feed(page)
        self.assertEqual(len(set(links.identifiers)),len(links.identifiers))
        self.assertFalse(links.targets-set(links.identifiers))
        self.assertEqual(page.count('<article id='),25)
        for item in ('6.09', '93.62', '8.47 (8/10)', '(9/10)', 'NC', '<b>D</b>', '†'):
            self.assertIn(item, page)

    def test_s6_join(self):
        records = {Path(r['recording']).name:r['recording_id'] for r in reviewer.rows('recordings')
                   if r['recording_id'].startswith('S4-10-')}
        def key(row, run):
            return (run, row['mode'], row['method'], row['profile'])
        cases = {key(r,records[r['run']]):r for r in reviewer.rows('communication')}
        data = reviewer.rows('replays')
        self.assertEqual(len(data),75)
        self.assertEqual(set(cases),{key(r,r['recording']) for r in data})
        for r in data:
            raw = cases[key(r,r['recording'])]
            self.assertEqual(raw['status'],r['status'])
            self.assertEqual(raw['converged'],r['converged'])
            if r['status']=='ok':
                self.assertLessEqual(abs(float(raw['team_ate_m'])*100-float(r['ATE_cm'])),0.05001)

    def test_doc_links(self):
        for page in [ROOT/'README.md', *(ROOT/'docs').glob('*.md')]:
            for url in re.findall(r'\]\(([^)]+)\)',page.read_text()):
                if '://' not in url:
                    self.assertTrue((page.parent/url.split('#')[0]).exists(),url)

    def test_invalid_scores_are_not_reported(self):
        for code, method, reason in [('S4-02-02','gbp','no full-team score'),
                                     ('S3B-08-02','mesa','diverged')]:
            result = subprocess.run([sys.executable, str(ROOT/'mtg.py'), 'rescore',
                                     code, method, '--out', 'work/unused'], capture_output=True, text=True)
            self.assertNotEqual(result.returncode,0)
            self.assertIn(reason,result.stderr)
