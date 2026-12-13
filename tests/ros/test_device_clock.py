import json
from pathlib import Path
import unittest
from chassis_driver.device_clock import FirmwareOdometry
from chassis_driver.kinematics import Odometry


def message(seq,tick,position):
    return b'ODOM '+json.dumps(dict(v=1,seq=seq,t_us=tick,pos=position)).encode()


class TimedOdometryTest(unittest.TestCase):
    def test_batched_arrival_uses_device_intervals_and_preserves_counts(self):
        clock=FirmwareOdometry();odom=Odometry()
        values=[]
        for i,arrival in enumerate((100.0,100.1,100.3,100.3001,100.4)):
            r,l,t,stamp=clock.parse(message(i+1,1000000+i*100000,[i*50,i*50]),arrival,arrival)
            values.append(odom.update(r,l,t))
            self.assertAlmostEqual(stamp,100.0+i*.1)
        self.assertAlmostEqual(values[-1]['linear'],50*.1350884841043611/1474.5/.1,places=6)
        self.assertGreater(values[-1]['x'],.018)

    def test_clock_reset_stale_and_corruption_rejected(self):
        clock=FirmwareOdometry();clock.parse(message(10,1000000,[0,0]),100,100)
        self.assertIsNone(clock.parse(message(10,1000000,[0,0]),100,100))
        with self.assertRaises(ValueError):clock.parse(message(1,10000,[0,0]),100.1,100.1)
        with self.assertRaises(ValueError):clock.check_stale(101)
        with self.assertRaises(ValueError):clock.parse(message(11,1100000,[0]),100.1,100.1)
        clock=FirmwareOdometry();clock.expect(10)
        with self.assertRaises(ValueError):clock.check_stale(11)

    def test_device_clock_retains_current_stage_source(self):
        import hashlib
        import chassis_driver.device_clock as module
        root=Path(__file__).resolve().parents[2]
        manifest=json.loads((root/'docs/migration/source-map.json').read_text())
        entry=next(e for e in manifest if e['destination'].endswith('/device_clock.py'))
        self.assertEqual(hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest(),
                         entry['source_sha256'])

    def test_delayed_first_packet_is_corrected_without_reconnection(self):
        clock=FirmwareOdometry()
        first=clock.parse(message(1,1000000,[0,0]),100.4,100.4)
        second=clock.parse(message(2,1100000,[50,50]),100.41,100.41)
        self.assertLess(clock.offset,99.4)
        self.assertLessEqual(second[3],100.41)
        self.assertGreater(second[3],first[3])
        self.assertAlmostEqual(second[2]-first[2],.1)

    def test_burst_arrivals_keep_tf_monotonic_and_device_velocity(self):
        clock=FirmwareOdometry()
        values=[clock.parse(message(i+1,1000000+i*100000,[i,i]),100.5,100.5)
                for i in range(5)]
        self.assertTrue(all(b[3]>a[3] for a,b in zip(values,values[1:])))
        self.assertEqual([round(b[2]-a[2],6) for a,b in zip(values,values[1:])],[.1]*4)

    def test_minimum_delay_does_not_hide_stale_device_samples(self):
        clock=FirmwareOdometry()
        clock.parse(message(1,1000000,[0,0]),100,100)
        # A ROS time jump cannot be concealed by updating the minimum offset.
        with self.assertRaisesRegex(ValueError,'mapping became invalid'):
            clock.parse(message(2,1100000,[1,1]),101.1,100.1)


if __name__=='__main__':unittest.main(verbosity=2)
