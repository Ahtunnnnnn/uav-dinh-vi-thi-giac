import unittest
import xml.etree.ElementTree as ET

import sua_dong_ho_sitl as clock


PX4 = '''<launch>
<arg name="vehicle" default="iris"/><arg name="fcu_url" default="udp://:14540@localhost:14557"/>
<include file="$(find px4)/launch/posix_sitl.launch"><arg name="vehicle" value="$(arg vehicle)"/></include>
<include file="$(find mavros)/launch/px4.launch"><arg name="fcu_url" value="$(arg fcu_url)"/>
<arg name="gcs_url" value=""/><arg name="respawn_mavros" value="false"/></include>
</launch>'''
NODE = '''<launch><arg name="fcu_url"/><arg name="config_yaml"/>
<node pkg="mavros" type="mavros_node" name="mavros" required="true" clear_params="true">
<param name="fcu_url" value="$(arg fcu_url)"/>
<rosparam command="load" file="$(arg pluginlists_yaml)"/>
<rosparam command="load" file="$(arg config_yaml)"/>
</node></launch>'''


class ClockTests(unittest.TestCase):
    def test_overrides_follow_original_configuration_loads(self):
        parent, child = clock.make_launches(PX4, NODE, "/home/tuan/uav_kiem_chung/new.launch")
        node = ET.fromstring(child).find("node")
        self.assertEqual(node.get("clear_params"), "true")
        self.assertEqual([element.tag for element in list(node)[-3:]], ["param"] * 3)
        actual = [(element.get("name"), element.get("type"), element.get("value"))
                  for element in list(node)[-3:]]
        self.assertEqual(actual, clock.OVERRIDES)
        includes = ET.fromstring(parent).findall("include")
        self.assertEqual(includes[0].get("file"), "$(find px4)/launch/posix_sitl.launch")
        self.assertEqual(includes[1].get("file"), "/home/tuan/uav_kiem_chung/new.launch")
        args = {a.get("name"): a.get("value") for a in includes[1].findall("arg")}
        self.assertEqual(args["fcu_url"], "$(arg fcu_url)")
        self.assertEqual(args["config_yaml"], "$(find mavros)/launch/px4_config.yaml")
        self.assertEqual(args["tgt_system"], "1")
        self.assertEqual(len(args), len(includes[1].findall("arg")))
        self.assertNotIn("EKF2", parent + child)

    def test_unexpected_launch_is_rejected(self):
        with self.assertRaises(RuntimeError):
            clock.make_launches("<launch/>", NODE, "new.launch")
        with self.assertRaises(RuntimeError):
            clock.make_launches(PX4, "<launch/>", "new.launch")

    def test_shared_domain_and_wrong_epoch(self):
        clock.check_domain(927.600, 927.620, 927.640)
        with self.assertRaises(RuntimeError):
            clock.check_domain(927.600, 1796591270.5, 927.640)
        with self.assertRaises(RuntimeError):
            clock.check_domain(927.600, 927.620, 926.0)
        with self.assertRaises(RuntimeError):
            clock.check_domain(0, 0, 0)

    def test_native_time_must_be_fresh(self):
        text = "  timestamp: 927620000 (0.004000 seconds ago)\n"
        self.assertEqual(clock.native_timestamp(text), 927.62)
        with self.assertRaises(RuntimeError):
            clock.native_timestamp(text.replace("0.004000", "2.000000"))
        with self.assertRaises(RuntimeError):
            clock.native_timestamp("never published")


if __name__ == "__main__":
    unittest.main()
