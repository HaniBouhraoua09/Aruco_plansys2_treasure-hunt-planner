#!/usr/bin/env python3
"""Oracle node for the treasure hunt.

Service /get_clue (treasure_hunt_interfaces/srv/GetClue):
given the ID of a marker, it returns the corresponding clue.
The content of the hunt is loaded from parameters (config/clues.yaml).
"""
import rclpy
from rclpy.node import Node
from treasure_hunt_interfaces.srv import GetClue


def build_clues(ids, locations, descriptions, clue_locs, key_locs,
                treasure_locs, key_here, treasure_here):
    """Return {marker_id: dict} from the parallel parameter lists."""
    n = len(ids)
    lists = [locations, descriptions, clue_locs, key_locs,
             treasure_locs, key_here, treasure_here]
    if any(len(lst) != n for lst in lists):
        raise ValueError('all the parameter lists must have the same length '
                         'as marker_ids')
    clues = {}
    for i, mid in enumerate(ids):
        clues[int(mid)] = {
            'location': locations[i],
            'description': descriptions[i],
            'clue_locations': [s.strip() for s in clue_locs[i].split(',') if s.strip()],
            'key_location': key_locs[i],
            'treasure_location': treasure_locs[i],
            'key_here': bool(key_here[i]),
            'treasure_here': bool(treasure_here[i]),
        }
    return clues


class Oracle(Node):

    def __init__(self):
        super().__init__('oracle')
        # Default hunt, used when no parameter file is given (e.g. plain `ros2 run`).
        # config/clues.yaml (loaded by oracle.launch.py) overrides these values.
        defaults = {
            'marker_ids': [1, 2, 3, 4],
            'locations': ['A', 'B', 'C', 'D'],
            'descriptions': ['There is a clue in C.',
                             'Here is the key!',
                             'The treasure is in D, but you need the key: it is in B.',
                             'Here is the treasure! You can open it only if you have the key.'],
            'clue_locations': ['C', '', '', ''],
            'key_locations': ['', '', 'B', ''],
            'treasure_locations': ['', '', 'D', ''],
            'key_here': [False, True, False, False],
            'treasure_here': [False, False, False, True],
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.clues = build_clues(g('marker_ids'), g('locations'), g('descriptions'),
                                 g('clue_locations'), g('key_locations'),
                                 g('treasure_locations'), g('key_here'),
                                 g('treasure_here'))
        self.srv = self.create_service(GetClue, 'get_clue', self.get_clue_cb)
        self.get_logger().info(f'Oracle ready, markers: {sorted(self.clues)}')

    def get_clue_cb(self, request, response):
        clue = self.clues.get(request.marker_id)
        if clue is None:
            response.valid = False
            response.description = f'Marker {request.marker_id} is not part of the hunt.'
            self.get_logger().warn(response.description)
            return response
        response.valid = True
        response.location = clue['location']
        response.description = clue['description']
        response.clue_locations = clue['clue_locations']
        response.key_location = clue['key_location']
        response.treasure_location = clue['treasure_location']
        response.key_here = clue['key_here']
        response.treasure_here = clue['treasure_here']
        self.get_logger().info(f'Marker {request.marker_id} ({clue["location"]}): '
                               f'{clue["description"]}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Oracle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()