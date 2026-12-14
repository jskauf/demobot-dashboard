"""Exercise mapping state in isolation with no ROS, network or drive commands."""
from unittest import TestCase, main
from unittest.mock import Mock, patch

import dashboard as d


class MappingHomeTest(TestCase):
    def test_first_verified_position_per_ticket(self):
        library = Mock(blocked=True)
        library.bridge.return_value = {}
        with (patch.object(d, 'map_library', library),
              patch.object(d, 'samples', {}),
              patch.object(d, 'map_reset', dict(ticket=1, pending=False, error=None))):
            def pose(position, online=True, ticket=1):
                d.Handler.receive_mapping(Mock(), {'ticket': ticket, 'wheels_online': online}, position)
                return d.telemetry()['mapping']['home']

            d.record('map', {})
            self.assertIsNone(pose([7, 6, 1]))
            library.blocked = False
            self.assertIsNone(pose([2, 3, 4], False))
            self.assertEqual(pose([3, 2, 1]), [3, 2])
            self.assertEqual(pose(None), [3, 2])
            self.assertEqual(pose([1, 4, 5]), [3, 2])
            d.invalidate_loaded_map()
            d.record('map', {})
            self.assertEqual(pose([-1, 1, 0], ticket=2), [-1, 1])
            self.assertEqual(pose([6, 7, 0], ticket=1), [-1, 1])


if __name__ == '__main__':
    main()
