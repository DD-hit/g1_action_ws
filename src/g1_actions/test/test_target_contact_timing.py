"""Freshness retries and one shared contact budget; no motor interfaces."""
import copy
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
from g1_actions.actions.elevator.task_node import PressTask

class TargetPreparationTests(unittest.TestCase):
    def fixture(self):
        now=[1.];latest=[{'stamp_sec':.6,'center_xy':[400.,200.]}]
        node=SimpleNamespace(cfg={'motion':{'max_target_age_s':.8}},
            requested_arm='auto',arm='auto',targets={'camera_calibration_id':'id','image_width':640},
            event=Mock(),lock_snapshot=Mock(),current_pose=lambda:{'xyz':[0.,0.,0.],'rpy':[0.,0.,0.]})
        node.target=lambda:copy.deepcopy(latest[0])
        node.poses=Mock(return_value={'approach':{},'press':{}})
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(now[0]*1e9)))
        return node,now,latest
    def test_target_expiring_during_preparation_is_replaced_before_lock(self):
        node,now,latest=self.fixture();calls=[0]
        def poses(target):
            calls[0]+=1
            if calls[0]==1:now[0]+=.5
            return {'approach':{},'press':{}}
        node.poses=poses
        def spin(*a,**k):now[0]+=.01;latest[0]['stamp_sec']=now[0]
        with patch('g1_actions.actions.elevator.task_node.camera_signature',return_value='id'),patch('g1_actions.actions.elevator.task_node.time.monotonic',side_effect=lambda:now[0]),patch.object(node,'spin_once',side_effect=spin,create=True):
            target,poses,selection=PressTask.prepare_target(node,2.,True)
        self.assertEqual(calls[0],2);self.assertEqual(node.arm,'right')
        self.assertGreater(target['stamp_sec'],.6)
        node.lock_snapshot.assert_called_once_with(target)
    def test_missing_fresh_target_times_out_without_locking(self):
        node,now,latest=self.fixture();node.target=Mock(side_effect=RuntimeError('No fresh vision result'))
        def spin(*a,**k):now[0]+=.2
        with patch('g1_actions.actions.elevator.task_node.time.monotonic',side_effect=lambda:now[0]),patch.object(node,'spin_once',side_effect=spin,create=True):
            with self.assertRaisesRegex(RuntimeError,'Timed out waiting for a fresh target snapshot'):
                PressTask.prepare_target(node,.4,True)
        node.lock_snapshot.assert_not_called()
    def test_calibration_mismatch_still_aborts_without_locking(self):
        node,now,latest=self.fixture()
        with patch('g1_actions.actions.elevator.task_node.camera_signature',return_value='different'),patch('g1_actions.actions.elevator.task_node.time.monotonic',side_effect=lambda:now[0]):
            with self.assertRaisesRegex(RuntimeError,'Camera configuration changed'):
                PressTask.prepare_target(node,2.,True)
        node.lock_snapshot.assert_not_called()

class ContactBudgetTests(unittest.TestCase):
    def test_hard_contact_budget_still_bounds_the_whole_contact_phase(self):
        node=SimpleNamespace(cfg={'motion':{'contact_timeout_s':3.5}})
        node.press_contact_started_at=10.
        for now,expected in ((10.,3.5),(12.7,.8),(13.5,0.),(14.,0.)):
            with self.subTest(now=now),patch('g1_actions.actions.elevator.task_node.time.monotonic',return_value=now):
                self.assertAlmostEqual(PressTask.contact_remaining(node),expected)

    def test_travel_budget_is_independent_from_the_dwell(self):
        node=SimpleNamespace(cfg={'motion':{
            'contact_timeout_s':3.5,'contact_travel_timeout_s':2.}})
        node.press_contact_started_at=10.
        for now,travel,hard in ((10.,2.,3.5),(11.7,.3,1.8),(12.,0.,1.5)):
            with self.subTest(now=now),patch('g1_actions.actions.elevator.task_node.time.monotonic',return_value=now):
                self.assertAlmostEqual(PressTask.contact_travel_remaining(node),travel)
                self.assertAlmostEqual(PressTask.contact_remaining(node),hard)

    def test_budgets_do_not_start_before_contact_region_is_entered(self):
        node=SimpleNamespace(cfg={'motion':{
            'contact_timeout_s':3.5,'contact_travel_timeout_s':2.}})
        node.press_contact_started_at=None
        with patch('g1_actions.actions.elevator.task_node.time.monotonic',return_value=100.):
            self.assertEqual(PressTask.contact_travel_remaining(node),2.)
            self.assertEqual(PressTask.contact_remaining(node),3.5)

    def test_invalid_budget_is_rejected(self):
        for value in (0.,-1.,float('nan'),float('inf')):
            with self.subTest(value=value),self.assertRaises(RuntimeError):
                PressTask.contact_travel_remaining(SimpleNamespace(cfg={'motion':{
                    'contact_timeout_s':3.5,'contact_travel_timeout_s':value}}))


class ContactEndpointToleranceTests(unittest.TestCase):
    def test_endpoint_accepts_measured_far_reach_tangent_sag_above_runtime_corridor(self):
        node=SimpleNamespace(
            cfg={'motion':{
                'contact_position_tolerance_m':.005,
                'contact_endpoint_tangent_tolerance_m':.030,
                'button_aperture_half_width_m':.020,
                'contact_corridor_slack_m':.005,
                'position_tolerance_m':.010,
            },'tools':{'right':{}}},
            arm='right',
            locked_target={'normal':[1.,0.,0.]},
            robot=SimpleNamespace(wrist_tip=lambda tool:[0.,0.,0.]),
            current_pose=lambda:{'xyz':[.1,.0262096,.0],'rpy':[0.,0.,0.]})
        target={'xyz':[.1,0.,0.],'rpy':[0.,0.,0.]}
        self.assertTrue(PressTask.close_to(node,target,contact=True))
        node.current_pose=lambda:{'xyz':[.1,.0301,.0],'rpy':[0.,0.,0.]}
        self.assertFalse(PressTask.close_to(node,target,contact=True))

    def test_endpoint_tolerance_keeps_normal_and_orientation_limits(self):
        node=SimpleNamespace(
            cfg={'motion':{
                'contact_position_tolerance_m':.005,
                'contact_endpoint_tangent_tolerance_m':.030,
                'position_tolerance_m':.010,
            },'tools':{'right':{}}},
            arm='right',
            locked_target={'normal':[1.,0.,0.]},
            robot=SimpleNamespace(wrist_tip=lambda tool:[0.,0.,0.]),
            current_pose=lambda:{'xyz':[.106,.020,.0],'rpy':[0.,0.,0.]})
        target={'xyz':[.1,0.,0.],'rpy':[0.,0.,0.]}
        self.assertFalse(PressTask.close_to(node,target,contact=True))

class ContactLimitTransitionTests(unittest.TestCase):
    def moving_press_fixture(self):
        from builtin_interfaces.msg import Time
        from brsd_msgs.msg import DualArmStatus
        now=[0.];stamp=Time(sec=1,nanosec=2)
        node=SimpleNamespace(cfg={'base_frame':'torso_link','tools':{'right':{}},
            'motion':{'speed':.72,'acceleration':.54,'hover_m':.012,
                      'contact_travel_timeout_s':3.,'contact_timeout_s':4.5,
                      'contact_endpoint_stable_s':.2,'command_timeout_s':5.}},
            arm='right',status_sequence=0,press_contact_started_at=None,motion_feedback={},
            locked_target={'point':[0.,0.,0.],'normal':[1.,0.,0.]},event=Mock(),health=Mock(),
            robot=SimpleNamespace(wrist_tip=lambda tool:[0.,0.,0.]),
            current_pose=lambda:{'xyz':[0.,0.,0.],'rpy':[0.,0.,0.]},
            close_to=Mock(return_value=True),destroy_publisher=Mock(),
            count_publishers=lambda topic:1)
        node.status=SimpleNamespace(current_state=DualArmStatus.IDLE)
        def publish(msg):
            node.status.current_state=DualArmStatus.MOVING
            node.motion_feedback[('MoveL',2,1,2)]={'phase':'accepted'}
        node.create_publisher=lambda *a:SimpleNamespace(
            publish=publish,get_subscription_count=lambda:1)
        node.get_clock=lambda:SimpleNamespace(
            now=lambda:SimpleNamespace(to_msg=lambda:stamp))
        node.wait=lambda predicate,*a: self.assertTrue(predicate())
        node.contact_remaining=lambda:PressTask.contact_remaining(node)
        node.contact_travel_remaining=lambda:PressTask.contact_travel_remaining(node)
        node.measure_press_completion=lambda target:PressTask.measure_press_completion(
            node,target)
        def cancel():node.status.current_state=DualArmStatus.IDLE
        node.cancel_motion=Mock(side_effect=cancel)
        def spin(*a,**k):now[0]+=.1;node.status_sequence+=1
        return node,now,spin

    def test_stable_measured_endpoint_ends_force_stalled_press_before_timeout(self):
        node,now,spin=self.moving_press_fixture()
        with patch('g1_actions.actions.elevator.task_node.time.monotonic',
                   side_effect=lambda:now[0]),patch.object(
                       node,'spin_once',side_effect=spin,create=True),patch(
                           'g1_actions.actions.elevator.task_node.rclpy.ok',
                           return_value=True):
            reached=PressTask.move(
                node,{'xyz':[.1,0.,0.],'rpy':[0.,0.,0.]},True,'PRESS')
        self.assertTrue(reached)
        node.cancel_motion.assert_called_once()
        self.assertTrue(node.press_completion['endpoint_reached'])
        self.assertLess(now[0]-node.press_contact_started_at,3.)

    def test_travel_limit_cancels_forward_motion_and_returns_for_withdrawal(self):
        from builtin_interfaces.msg import Time
        from brsd_msgs.msg import DualArmStatus
        now=[0.];stamp=Time(sec=1,nanosec=2)
        node=SimpleNamespace(cfg={'base_frame':'torso_link','tools':{'right':{}},
            'motion':{'speed':.35,'acceleration':.3,'hover_m':.012,
                      'contact_travel_timeout_s':1.,'contact_timeout_s':3.5,
                      'command_timeout_s':5.}},
            arm='right',status_sequence=0,press_contact_started_at=None,motion_feedback={},
            locked_target={'point':[0.,0.,0.],'normal':[1.,0.,0.]},event=Mock(),health=Mock(),
            robot=SimpleNamespace(wrist_tip=lambda tool:[0.,0.,0.]),
            current_pose=lambda:{'xyz':[0.,0.,0.],'rpy':[0.,0.,0.]},
            close_to=Mock(return_value=False),destroy_publisher=Mock(),count_publishers=lambda topic:1)
        node.status=SimpleNamespace(current_state=DualArmStatus.IDLE)
        def publish(msg):
            node.status.current_state=DualArmStatus.MOVING
            node.motion_feedback[('MoveL',2,1,2)]={'phase':'accepted'}
        node.create_publisher=lambda *a:SimpleNamespace(publish=publish,get_subscription_count=lambda:1)
        node.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:stamp))
        node.wait=lambda predicate,*a: self.assertTrue(predicate())
        node.contact_remaining=lambda:PressTask.contact_remaining(node)
        node.contact_travel_remaining=lambda:PressTask.contact_travel_remaining(node)
        def cancel():node.status.current_state=DualArmStatus.IDLE
        node.cancel_motion=Mock(side_effect=cancel)
        def spin(*a,**k):now[0]+=.25;node.status_sequence+=1
        with patch('g1_actions.actions.elevator.task_node.time.monotonic',side_effect=lambda:now[0]),patch.object(node,'spin_once',side_effect=spin,create=True),patch('g1_actions.actions.elevator.task_node.rclpy.ok',return_value=True):
            reached=PressTask.move(node,{'xyz':[.1,0.,0.],'rpy':[0.,0.,0.]},True,'PRESS')
        self.assertFalse(reached);node.cancel_motion.assert_called_once()
        self.assertEqual(node.press_completion['termination'],'contact_time_limit')
        self.assertEqual(node.press_completion['termination_detail'],'contact_travel_time_limit')
        self.assertFalse(node.press_completion['endpoint_reached'])
        self.assertAlmostEqual(now[0]-node.press_contact_started_at,1.)

    def test_driver_checks_precede_target_selection(self):
        order=[]
        class StopBeforeMotion(Exception):pass
        node=SimpleNamespace(cfg={'motion':{'pause_inference_on_lock':False}},
            check_execution_ready=lambda:order.append('driver_checks'))
        def prepare(*a):order.append('target_selection');raise StopBeforeMotion()
        node.prepare_target=prepare
        with self.assertRaises(StopBeforeMotion):PressTask.run(node,True,2.,False)
        self.assertEqual(order,['driver_checks','target_selection'])

class HoverReturnTests(unittest.TestCase):
    def test_noncontact_trial_returns_to_its_captured_initial_pose(self):
        initial={'xyz':[.01,-.2,-.11],'rpy':[0.,1.3,0.]}
        approach={'xyz':[.2,-.1,.1],'rpy':[0.,0.,0.]}
        node=SimpleNamespace(cfg={'camera':{'verified':False},'tools':{'right':{'verified':False}},
            'motion':{'pause_inference_on_lock':False,
            'approach_m':.06,'command_timeout_s':5.}},arm='right',initial_pose=initial,
            check_execution_ready=Mock(),prepare_target=Mock(return_value=({},
                {'approach':approach},{})),event=Mock(),health=Mock(),
            configure_panel=Mock(),move=Mock(),spin_once=Mock(),
            waist=SimpleNamespace(has_upper_body_authority=True))
        clock=iter([0.,1.,2.,3.])
        with patch('g1_actions.actions.elevator.task_node.motion_scales',return_value=(.25,.15)),patch('g1_actions.actions.elevator.hover_guard.HoverGuard',return_value=SimpleNamespace(minimum_seen=.06)),patch('g1_actions.actions.elevator.task_node.time.monotonic',side_effect=lambda:next(clock)):
            PressTask.run(node,execute=True,wait_s=2.,hover_only=True)
        self.assertEqual(node.move.call_count,2)
        self.assertEqual(node.move.call_args_list[0].args,(approach,False,'HOVER_APPROACH'))
        self.assertEqual(node.move.call_args_list[1].args,(initial,False,'HOVER_RETURN'))

class TangentCorrectionTests(unittest.TestCase):
    def fixture(self,error):
        import numpy as np
        node=SimpleNamespace(cfg={
            'motion':{
                'approach_tangent_correction_limit_m':.015,
                'contact_timeout_s':3.5,
            },
            'tools':{'right':{}},
        },arm='right')
        node.robot=SimpleNamespace(wrist_tip=lambda tool:[.05,0.,0.])
        node.current_pose=lambda:{'xyz':error,'rpy':[0.,0.,0.]}
        node.event=Mock()
        poses={
            'approach':{'xyz':[.1,0.,0.],'rpy':[0.,0.,0.]},
            'press':{'xyz':[.2,0.,0.],'rpy':[0.,0.,0.],'tcp_xyz':[.25,0.,0.]},
        }
        return node,np,poses

    def test_measured_tangent_sag_moves_only_the_final_press_target(self):
        node,np,poses=self.fixture([0.,-.008,.004])
        PressTask.correct_press_target(
            node,poses,{'normal':[-1.,0.,0.]})
        np.testing.assert_allclose(poses['press']['xyz'],[.2,.008,-.004])
        np.testing.assert_allclose(poses['press']['tcp_xyz'],[.25,.008,-.004])
        np.testing.assert_allclose(poses['approach']['xyz'],[.1,0.,0.])

    def test_correction_is_clamped_and_normal_error_is_ignored(self):
        node,np,poses=self.fixture([.003,-.020,-.020])
        PressTask.correct_press_target(
            node,poses,{'normal':[-1.,0.,0.]})
        applied=np.asarray(poses['press']['xyz'])-np.array([.2,0.,0.])
        self.assertAlmostEqual(np.linalg.norm(applied),.015)
        self.assertAlmostEqual(applied[0],0.)
        self.assertTrue(node.event.call_args.kwargs['clamped'])

if __name__=='__main__':unittest.main()
