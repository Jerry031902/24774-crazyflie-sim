"""A dynamic payload and tension-only hard distance joint, not a kinematic prop."""
from pathlib import Path
import numpy as np
from .geometry import ANCHOR,LENGTH,LOAD_RADIUS,kinematics
PAYLOAD='/World/SuspendedPayload';JOINT='/World/PayloadDistanceJoint'
class PhysicalLoad:
 def __init__(self,runtime,sim,position,velocity,length=LENGTH):
  from pxr import UsdGeom,UsdPhysics,PhysxSchema,Gf,Sdf
  from isaacsim.core.prims import RigidPrim
  from isaacsim.core.utils.stage import get_current_stage
  self.runtime,self.sim=runtime,sim;self.stage=get_current_stage();self.contacts=[];self.time_s=0.;self.previous_velocity=None
  sim.stop();stage=self.stage
  scene=PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath(runtime.PHYSICS_PRIM_PATH));scene.CreateEnableGPUDynamicsAttr(False)
  scene.CreateEnableCCDAttr(True)
  sphere=UsdGeom.Sphere.Define(stage,PAYLOAD);sphere.CreateRadiusAttr(LOAD_RADIUS);sphere.CreateDisplayColorAttr([Gf.Vec3f(1.,.35,.02)])
  load_pos=np.asarray(position)+ANCHOR+np.array([0,0,-length]);UsdGeom.XformCommonAPI(sphere).SetTranslate(Gf.Vec3d(*load_pos))
  UsdPhysics.CollisionAPI.Apply(sphere.GetPrim());UsdPhysics.RigidBodyAPI.Apply(sphere.GetPrim())
  mass=UsdPhysics.MassAPI.Apply(sphere.GetPrim());mass.CreateMassAttr(.005);mass.CreateCenterOfMassAttr(Gf.Vec3f(0));mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*([.4*.005*LOAD_RADIUS**2]*3)))
  collision=PhysxSchema.PhysxCollisionAPI.Apply(sphere.GetPrim());collision.CreateContactOffsetAttr(.0002);collision.CreateRestOffsetAttr(0.)
  for path in (runtime.BODY_PRIM_PATH,PAYLOAD):
   prim=stage.GetPrimAtPath(path);rigid=PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
   rigid.CreateLinearDampingAttr(0.);rigid.CreateAngularDampingAttr(0.);rigid.CreateSolverPositionIterationCountAttr(32);rigid.CreateSolverVelocityIterationCountAttr(8);rigid.CreateSleepThresholdAttr(0.);rigid.CreateEnableCCDAttr(True)
   report=PhysxSchema.PhysxContactReportAPI.Apply(prim);report.CreateThresholdAttr(0.) if hasattr(report,'CreateThresholdAttr') else report.CreatePhysxContactReportThresholdAttr(0.)
  # D6 distance high limit is a unilateral spherical upper bound. All three
  # translations and rotations remain free apart from this distance limit.
  # This avoids the native PxDistanceJoint's scale-dependent tolerance and
  # relies on the documented Omni Physics 107.3 D6 distance-limit schema.
  joint=UsdPhysics.Joint.Define(stage,JOINT)
  UsdPhysics.LimitAPI.Apply(joint.GetPrim(),'distance').CreateHighAttr(length)
  tuning=PhysxSchema.PhysxLimitAPI.Apply(joint.GetPrim(),'distance')
  if hasattr(tuning,'CreateContactDistanceAttr'):tuning.CreateContactDistanceAttr(.0001)
  binding=f'UsdPhysics.Joint (D6) with distance high={length:.2f}m, no lower limit'
  joint.CreateBody0Rel().SetTargets([Sdf.Path(runtime.BODY_PRIM_PATH)]);joint.CreateBody1Rel().SetTargets([Sdf.Path(PAYLOAD)])
  joint.CreateLocalPos0Attr(Gf.Vec3f(*ANCHOR));joint.CreateLocalPos1Attr(Gf.Vec3f(0));joint.CreateCollisionEnabledAttr(False)
  if hasattr(joint,'CreateExcludeFromArticulationAttr'):joint.CreateExcludeFromArticulationAttr(True)
  self.payload=RigidPrim(PAYLOAD,name='suspended_payload',reset_xform_properties=False)
  # reset_runtime reinitializes body handles without changing its mass/inertia.
  from controllers.constant_thrust import ConstantThrustController
  runtime.reset_runtime(sim,ConstantThrustController(0.));self.payload.initialize()
  runtime._body.set_world_poses(positions=np.array([position]),orientations=np.array([[1.,0,0,0]]));runtime._body.set_linear_velocities(np.array([velocity],dtype=np.float32));runtime._body.set_angular_velocities(np.zeros((1,3),dtype=np.float32))
  self.payload.set_world_poses(positions=np.array([load_pos]),orientations=np.array([[1.,0,0,0]]));self.payload.set_linear_velocities(np.array([velocity],dtype=np.float32));self.payload.set_angular_velocities(np.zeros((1,3),dtype=np.float32))
  if not np.isclose(self.payload.get_masses()[0],.005,rtol=1e-5):raise RuntimeError('Payload PhysX mass mismatch')
  from omni.physx import get_physx_simulation_interface
  from pxr import PhysicsSchemaTools
  self.path=PhysicsSchemaTools.intToSdfPath;self.subscription=get_physx_simulation_interface().subscribe_contact_report_events(self.on_contact)
  self.model=dict(body_mass_kg=.03,payload_mass_kg=.005,cable_length_m=length,anchor_body_m=ANCHOR.tolist(),payload_radius_m=LOAD_RADIUS,joint=binding,minimum_distance_enabled=False,maximum_distance_m=length,drag=False,solver_position_iterations=32,solver_velocity_iterations=8,cable_collision='Conservative geometric capsule scoring only; massless distance joint has no rope surface collider',ranger_self_occlusion='Payload excluded to match the MATLAB model')
 def read(self):
  p,q=self.payload.get_world_poses();v=self.payload.get_linear_velocities()[0].copy();a=np.zeros(3) if self.previous_velocity is None else (v-self.previous_velocity)/.001;self.previous_velocity=v.copy()
  return dict(position_m=p[0].copy(),orientation_wxyz=q[0].copy(),linear_velocity_m_s=v,acceleration_m_s2=a)
 def on_contact(self,headers,data):
  for h in headers:
   if not h.num_contact_data:continue
   paths=[str(self.path(h.actor0)),str(self.path(h.actor1)),str(self.path(h.collider0)),str(self.path(h.collider1))]
   impulse=sum(float(np.linalg.norm(data[i].impulse)) for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data))
   separation=min(float(data[i].separation) for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data))
   self.contacts.append(dict(t=self.time_s,paths=paths,impulse_N_s=impulse,separation_m=separation))
 def box_contact(self):
  for c in self.contacts:
   if c['impulse_N_s']>1e-10 and any('/World/Obstacles/Box' in p for p in c['paths']):return ('load' if any(PAYLOAD in p for p in c['paths']) else 'body'),c
  return '',None
