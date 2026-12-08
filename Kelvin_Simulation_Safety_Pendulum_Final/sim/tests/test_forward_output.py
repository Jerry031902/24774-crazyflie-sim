"""Regression: Kit may terminate the process directly from app.close()."""
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from forward_safety_experiment import finish_case,json_numeric


class OutputTests(unittest.TestCase):
    def test_isaac_float32_and_nested_numpy_data_saved_before_close(self):
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)
            class App:
                def close(self):
                    self.saved=json.loads((output/'result.json').read_text())
                    raise SystemExit(0)
            app=App()
            result=dict(success=np.bool_(True),min_true_gap=np.float32(.158),count=np.int64(3),
                        nested={'position':np.array([1.,4.,.3],dtype=np.float32),
                                'values':[np.float16(.1),np.float64(.2)]})
            with contextlib.redirect_stdout(io.StringIO()),self.assertRaises(SystemExit):
                finish_case(output,[{'t':np.float32(1.),'command':np.float32(0.)}],result,app)
            self.assertTrue(app.saved['success']);self.assertEqual(app.saved['count'],3)
            self.assertAlmostEqual(app.saved['min_true_gap'],.158,places=6)
            self.assertEqual(app.saved['nested']['position'][:2],[1.,4.])

    def test_numpy_nonfinite_values_still_rejected(self):
        for value in (np.float32(np.nan),np.float32(np.inf),np.array([np.nan],dtype=np.float32)):
            with self.assertRaises(ValueError):
                json.dumps({'measurement':value},allow_nan=False,default=json_numeric)

    def test_unknown_objects_are_not_silently_stringified(self):
        with self.assertRaises(TypeError):json.dumps({'bad':object()},default=json_numeric)

    def test_results_are_closed_before_shutdown_exits(self):
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)
            class App:
                def close(self):
                    self.result=json.loads((output/'result.json').read_text())
                    self.trace=(output/'trace.csv').read_text()
                    raise SystemExit(0)
            app=App()
            with contextlib.redirect_stdout(io.StringIO()),self.assertRaises(SystemExit):
                finish_case(output,[{'t':1.,'command':0.}],{'success':False,'error':'example_failure'},app)
            self.assertEqual(app.result['error'],'example_failure')
            self.assertIn('command',app.trace)
            self.assertFalse((output/'result.json.tmp').exists())

    def test_manifest_survives_immediate_os_exit(self):
        root=Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            code="""import os,sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from forward_safety_experiment import finish_case
class App:
    def close(self):os._exit(0)
finish_case(Path(sys.argv[2]),[{'t':1.}],{'success':True},App())
"""
            proc=subprocess.run([sys.executable,'-c',code,str(root),directory],capture_output=True,text=True)
            self.assertEqual(proc.returncode,0,proc.stderr)
            self.assertTrue(json.loads((Path(directory)/'result.json').read_text())['success'])
            self.assertTrue((Path(directory)/'trace.csv').is_file())


if __name__=='__main__':unittest.main()
