"""Reporting regressions: protective landings must not hide unrelated failures."""
import importlib.util
import json
from pathlib import Path
import unittest

SCRIPT=Path(__file__).resolve().parents[1]/'analyze_campaign.py'
spec=importlib.util.spec_from_file_location('native_campaign',SCRIPT)
campaign=importlib.util.module_from_spec(spec);spec.loader.exec_module(campaign)


class CampaignTests(unittest.TestCase):
    def test_reason17_alone_is_not_a_protection_success(self):
        meta={'note':json.dumps({'freeze':True}),'result':{'reason':17},'status':'ended'}
        self.assertEqual(campaign.outcome(meta,'',[]),'incomplete_or_error')
        stale=[{'wbsafety.reason':'3','wbsafety.age':'.36','wbsafety.freeze':'1'}]
        self.assertEqual(campaign.outcome(meta,'Safety Ranger data stale; landing',stale),
                         'expected_stale_landing')

    def test_unrelated_boundary_landing_is_not_counted_as_fault_success(self):
        meta={'note':json.dumps({'freeze':True}),'result':{'reason':10},'status':'ended'}
        stale=[{'wbsafety.reason':'3','wbsafety.age':'.36','wbsafety.freeze':'1'}]
        self.assertEqual(campaign.outcome(meta,'Safety Ranger data stale; landing',stale),
                         'boundary_landing')

    def test_no_mission_completion_without_normal_done_reason(self):
        self.assertEqual(campaign.outcome({'note':'{}','status':'completed','result':{'reason':17}},'',[]),
                         'incomplete_or_error')

    def test_published_attempts_include_failed_retries(self):
        root=SCRIPT.parents[2];evidence=SCRIPT.parent/'evidence/2026-11-29'
        report=campaign.collect(root,evidence)
        self.assertEqual(report['groups']['clean_v5']['on']['attempts'],4)
        self.assertEqual(report['groups']['clean_v5']['on']['completed'],3)
        self.assertEqual(report['groups']['fan_v5']['on']['attempts'],3)
        self.assertEqual(report['groups']['fan_v5']['on']['completed'],2)
        self.assertEqual(report['groups']['freeze_v5']['on']['expected_stale_landings'],3)
        self.assertFalse(any(r['profile_mismatches'] for r in report['rows']))


if __name__=='__main__':unittest.main()
