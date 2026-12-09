"""Actual cffirmware boundary tests; run after rebuilding the bindings."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
import csv
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
try:
    import cffirmware as cf
except ImportError:
    cf=None

@unittest.skipIf(cf is None,"Rebuild cffirmware first; these tests require real C bindings")
class LQRBindingTests(unittest.TestCase):
    @staticmethod
    def state(t=0,yaw=0):
        return dict(time_s=t,position_m=(0.,0.,1.),linear_velocity_m_s=(0.,0.,0.),
                    angular_velocity_rad_s=(0.,0.,0.),
                    orientation_wxyz=(math.cos(yaw/2),0.,0.,math.sin(yaw/2)))
    def test_factory_selects_lqr_and_retains_z_and_yaw(self):
        from run_sim import make_controller
        c=make_controller("firmware_lqr")
        out=c.compute(self.state(),dict(position_m=(.1,0,1),yaw_rad=.2))
        self.assertTrue(cf.horizontalLqrGetEnabled())
        self.assertEqual(c.setpoint.mode.z,cf.modeAbs)
        self.assertAlmostEqual(c.setpoint.attitude.yaw,math.degrees(.2),places=5)
        self.assertLess(out["horizontal_control"]["pitch_ref_deg"],0)
        self.assertGreater(out["control_legacy"][0],0)
    def test_body_velocity_interface_and_brake_priority(self):
        from controllers.firmware_pid import FirmwarePIDController
        c=FirmwarePIDController(horizontal_lqr=True)
        target=dict(position_m=(100,100,1),velocity_body_m_s=(.2,0),yaw_rate_rad_s=.1)
        out=c.compute(self.state(yaw=math.pi/2),target)
        self.assertEqual(out["horizontal_control"]["lqr_mode"],2)
        self.assertLess(out["horizontal_control"]["pitch_ref_deg"],0)
        self.assertAlmostEqual(out["horizontal_control"]["roll_ref_deg"],0,places=5)
        for i in range(1,11):
            out=c.compute(self.state(i*.001,yaw=math.pi/2),dict(target,brake=True))
        self.assertEqual(out["horizontal_control"]["lqr_mode"],3)
        self.assertEqual(c.setpoint.mode.z,cf.modeAbs)
        self.assertEqual(c.setpoint.attitudeRate.yaw,0)
        self.assertEqual(c.setpoint.velocity.x,0)
        self.assertAlmostEqual(out["horizontal_control"]["pitch_ref_deg"],0,places=5)
    def test_reset_and_baseline_selection(self):
        from controllers.firmware_pid import FirmwarePIDController
        c=FirmwarePIDController(horizontal_lqr=True)
        c.compute(self.state(),dict(position_m=(0,0,1),brake=True))
        c.reset()
        out=c.compute(self.state(),dict(position_m=(.1,0,1)))
        self.assertEqual(out["horizontal_control"]["lqr_mode"],1)
        c=FirmwarePIDController(horizontal_lqr=False)
        out=c.compute(self.state(),dict(position_m=(.1,0,1)))
        self.assertFalse(cf.horizontalLqrGetEnabled())
        self.assertEqual(out["horizontal_control"]["lqr_mode"],0)
    def test_ekf_lqr_uses_estimate_and_configured_delay(self):
        from run_sim import make_controller
        c=make_controller("ekf_lqr",noise=True,seed=7,delays_ms={"flow":20,"tof":20})
        self.assertEqual(c.mode,"ekf_closed_loop")
        self.assertEqual(c.suite.delays["flow"],20)
        # Ground truth XYZ is far from the initial estimator state.
        truth=self.state();truth["position_m"]=(8.,9.,1.)
        out=c.compute(truth,dict(position_m=(.1,0,1)))
        np.testing.assert_allclose(out["estimate_used"]["position_m"][:2],[0,0])
        self.assertEqual(out["horizontal_control"]["lqr_mode"],1)
        self.assertLess(abs(out["horizontal_control"]["pitch_ref_deg"]),2)
        self.assertEqual(out["horizontal_control"]["roll_ref_deg"],0)
    def test_flight_csv_contains_control_commands(self):
        from controllers.firmware_pid import FirmwarePIDController
        from actuators import MotorActuator
        from flight_demo import FlightLog
        c=FirmwarePIDController(horizontal_lqr=True)
        target=dict(position_m=(.1,0,1));state=self.state()
        out=c.compute(state,target)
        out.update(MotorActuator(None).convert(out["motor_commands"]))
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"flight.csv";log=FlightLog(path)
            try: log.write(state,target,out,"hold")
            finally: log.close()
            with path.open() as file: row=next(csv.DictReader(file))
            self.assertEqual(float(row["pid_angle_limit_deg"]),20.)
            self.assertEqual(float(row["horizontal_angle_limit_deg"]),10.)
            self.assertEqual(int(row["lqr_enabled"]),1)
            self.assertEqual(int(row["lqr_mode"]),1)
            self.assertLess(float(row["pitch_ref_deg"]),0)

    def test_pid_limit_defaults_explicit_override_and_float_conversion(self):
        from controllers.firmware_pid import resolve_pid_angle_limit
        self.assertEqual(resolve_pid_angle_limit(None), 20.)
        self.assertEqual(resolve_pid_angle_limit(None, comparison_demo=True), 10.)
        self.assertEqual(resolve_pid_angle_limit(16., comparison_demo=True), 16.)
        self.assertEqual(resolve_pid_angle_limit(17.12345678), float(np.float32(17.12345678)))
        for invalid in [0., -1., 30.01, float("nan"), float("inf"), 1e-100]:
            with self.assertRaises(ValueError):
                resolve_pid_angle_limit(invalid)

    def test_actual_limits_and_saturation_for_each_controller(self):
        from run_sim import make_controller
        for mode, requested, expected in [("firmware_pid", 20., 20.), ("firmware_pid", 10., 10.),
                                           ("firmware_pid", 15., 15.), ("firmware_lqr", 20., 10.),
                                           ("ekf_lqr", 15., 10.)]:
            with self.subTest(mode=mode, requested=requested):
                controller = make_controller(mode, pid_angle_limit_deg=requested)
                state = self.state()
                state["linear_velocity_m_s"] = (-10., 0., 0.)
                out = controller.compute(state, {"position_m": (100., 0., 1.)})
                self.assertEqual(out["angle_limits"], {"pid_angle_limit_deg": requested,
                                                     "horizontal_angle_limit_deg": expected})
                self.assertAlmostEqual(abs(out["horizontal_control"]["pitch_ref_deg"]), expected, places=4)

    def test_motors_off_takes_priority_over_lqr_brake(self):
        from run_sim import make_controller
        controller = make_controller("firmware_lqr")
        controller.compute(self.state(), {"position_m": (0., 0., 1.), "brake": True})
        for step in range(1, 11):
            out = controller.compute(self.state(step * .001), {"motors_off": True, "brake": True})
        modes = controller.setpoint.mode
        self.assertEqual((modes.x, modes.y, modes.z, modes.yaw), (cf.modeDisable,) * 4)
        np.testing.assert_array_equal(out["motor_commands"], [0, 0, 0, 0])

    def test_existing_pid_does_not_consume_the_new_lqr_brake_flag(self):
        from run_sim import make_controller
        c = make_controller("firmware_pid")
        c.compute(self.state(), {"position_m": (1., 0., 1.), "brake": True})
        self.assertEqual(c.setpoint.mode.x, cf.modeAbs)
        self.assertEqual(c.setpoint.mode.yaw, cf.modeAbs)

if __name__=="__main__":
    unittest.main()

