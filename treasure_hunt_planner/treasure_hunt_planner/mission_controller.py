#!/usr/bin/env python3
"""Mission controller of the treasure hunt: plan, execute, learn, replan.

    loop:
        if a plan for (treasure_found) exists:  execute it -> done
        else:
            unread = { l | (target l) and not (clue_read l) }
            if unread is empty: fail (the hunt cannot be completed)
            goal = (and (clue_read l) for l in unread); plan and execute it
            # read_clue adds to the knowledge base what the oracle reveals

The initial knowledge base is built from locations.yaml (one PDDL object per location)
and from parameters (robot name, start location, first clue). Nothing about the clues is
hard-coded: they are learnt at run time by the read_clue executor.
"""
import math
import os
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from plansys2_msgs.action import ExecutePlan
from plansys2_support_py.DomainExpertClient import DomainExpertClient
from plansys2_support_py.ExecutorClient import ExecutorClient
from plansys2_support_py.PlannerClient import PlannerClient
from rclpy.node import Node

from treasure_hunt_planner.knowledge_base import KnowledgeBase


def plan_to_str(plan):
    return '\n'.join(f'    {it.time:7.3f}: {it.action:<38} [{it.duration:.1f}]'
                     for it in plan.items)


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')
        self.declare_parameter('locations_file', os.path.join(
            get_package_share_directory('treasure_hunt'), 'config', 'locations.yaml'))
        self.declare_parameter('robot', 'rosbot')
        self.declare_parameter('start_location', 'start')
        self.declare_parameter('initial_targets', ['a'])   # "at the beginning: a clue in A"
        self.declare_parameter('max_failures', 5)
        self.declare_parameter('start_delay', 5.0)          # s, for Nav2 / AMCL to settle
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        with open(p('locations_file')) as f:
            data = yaml.safe_load(f)
        self.locations = {str(k).lower(): (float(v['x']), float(v['y'])) for k, v in data.items()}
        self.robot = p('robot')
        self.pose = None
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_cb, 10)

        self.kb = KnowledgeBase(self, timeout=10.0)
        self.domain_client = DomainExpertClient(self)
        self.planner = PlannerClient(self)
        self.executor_client = ExecutorClient(self)
        self.step_n = 0

    def pose_cb(self, msg):
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    # ----------------------------------------------------------------- knowledge base
    def init_knowledge(self):
        self.get_logger().info('waiting for PlanSys2...')
        if not self.kb.wait_ready(timeout=120.0):
            raise RuntimeError('the problem expert is not available')
        self.kb.add_instance(self.robot, 'robot')
        for loc in self.locations:
            self.kb.add_instance(loc, 'location')
        start = self.get_parameter('start_location').value.lower()
        self.kb.add_predicate('robot_at', self.robot, start)
        self.kb.add_predicate('robot_free', self.robot)
        for t in self.get_parameter('initial_targets').value:
            self.kb.add_predicate('target', t.lower())
        self.log_facts('initial knowledge base')

    def facts(self):
        return self.kb.predicates() or []

    def log_facts(self, title):
        facts = sorted(self.facts())
        self.get_logger().info(f'{title}:\n    ' + ' '.join(f'({" ".join(f)})' for f in facts))

    def repair_knowledge(self):
        """After a failed action the KB may miss robot_at / robot_free: put them back."""
        facts = self.facts()
        for f in facts:
            if f[0] == 'marker_in_view':
                self.kb.remove_predicate(*f)
        if not any(f[0] == 'robot_free' for f in facts):
            self.kb.add_predicate('robot_free', self.robot)
        at = [f for f in facts if f[0] == 'robot_at']
        if self.pose is not None:  # the location the robot is closest to
            near = min(self.locations, key=lambda l: math.dist(self.locations[l], self.pose))
        else:
            near = at[0][2] if at else self.get_parameter('start_location').value
        for f in at:
            if f[2] != near:
                self.kb.remove_predicate(*f)
        if not any(f[0] == 'robot_at' and f[2] == near for f in facts):
            self.kb.add_predicate('robot_at', self.robot, near)
        self.log_facts('knowledge base repaired')

    # ----------------------------------------------------------------- plan / execute
    def get_plan(self, goal):
        if not self.kb.set_goal(goal):
            return None
        domain = self.domain_client.get_domain()
        problem = self.kb.problem()
        if domain is None or problem is None:
            self.get_logger().error('cannot get the domain / problem')
            return None
        return self.planner.get_plan(domain, problem)

    def execute(self, plan):
        if not self.executor_client.start_plan_execution(plan):
            return False
        while rclpy.ok() and self.executor_client.execute_and_check_plan(verbose=False):
            time.sleep(0.2)
        result = self.executor_client.get_result()
        ok = result is not None and result.result == ExecutePlan.Result.SUCCESS
        if not ok and result is not None:
            for st in result.action_execution_status:
                if st.status in (st.FAILED, st.CANCELLED):
                    self.get_logger().error(f'    {st.action} {" ".join(st.arguments)}: '
                                            f'{st.message_status}')
        return ok

    # ----------------------------------------------------------------- mission loop
    def run(self):
        self.init_knowledge()
        time.sleep(self.get_parameter('start_delay').value)
        failures = 0
        while rclpy.ok():
            self.step_n += 1
            self.get_logger().info(f'========== STEP {self.step_n} ==========')

            # 1. the real goal
            plan = self.get_plan('(and (treasure_found))')
            if plan is not None:
                self.get_logger().info(f'(treasure_found) can be planned:\n{plan_to_str(plan)}')
                if self.execute(plan):
                    self.log_facts('final knowledge base')
                    self.get_logger().info('MISSION COMPLETED: the treasure has been found!')
                    return True
            else:
                # 2. not enough knowledge: explore the clues known and not read yet
                facts = self.facts()
                unread = sorted({f[1] for f in facts if f[0] == 'target'} -
                                {f[1] for f in facts if f[0] == 'clue_read'})
                self.get_logger().info('(treasure_found) cannot be planned yet; '
                                       f'clues to read: {unread}')
                if not unread:
                    self.get_logger().error('nothing left to explore: '
                                            'the hunt cannot be completed')
                    return False
                goal = '(and ' + ' '.join(f'(clue_read {l})' for l in unread) + ')'
                plan = self.get_plan(goal)
                if plan is None:
                    self.get_logger().error(f'no plan for the exploration goal {goal}')
                else:
                    self.get_logger().info(f'exploration goal {goal}:\n{plan_to_str(plan)}')
                    if self.execute(plan):
                        self.log_facts('knowledge base after the exploration')
                        continue
            # here only after a failure
            failures += 1
            if failures > self.get_parameter('max_failures').value:
                self.get_logger().error('too many failures: mission aborted')
                return False
            self.get_logger().warn(f'plan failed ({failures}): repairing the knowledge base '
                                   'and replanning')
            self.repair_knowledge()
        return False


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
