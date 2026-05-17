#!/usr/bin/env python3

import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class MapManagerNode(Node):
    def __init__(self):
        super().__init__('map_manager')

        self.declare_parameter(
            'map_directory',
            '/home/thehashtagboy/wheelchair_maps'
        )

        self.service = self.create_service(
            Trigger,
            '/map_manager/list_maps',
            self.list_maps_callback
        )

        map_directory = self.get_parameter('map_directory').value
        self.get_logger().info(f'Map Manager started.')
        self.get_logger().info(f'Map directory: {map_directory}')
        self.get_logger().info('Service available: /map_manager/list_maps')

    def list_maps_callback(self, request, response):
        map_directory = Path(
            self.get_parameter('map_directory').value
        )

        if not map_directory.exists():
            response.success = False
            response.message = json.dumps({
                'error': f'Map directory does not exist: {map_directory}'
            })
            return response

        grouped_maps = {}

        for file_path in map_directory.iterdir():
            if not file_path.is_file():
                continue

            if file_path.suffix not in ['.yaml', '.pgm', '.posegraph']:
                continue

            map_name = file_path.stem

            if map_name not in grouped_maps:
                grouped_maps[map_name] = {
                    'name': map_name,
                    'yamlPath': '',
                    'pgmPath': '',
                    'posegraphPath': '',
                    'hasYaml': False,
                    'hasPgm': False,
                    'hasPosegraph': False,
                    'modifiedTime': 0.0,
                }

            modified_time = file_path.stat().st_mtime
            grouped_maps[map_name]['modifiedTime'] = max(
                grouped_maps[map_name]['modifiedTime'],
                modified_time
            )

            if file_path.suffix == '.yaml':
                grouped_maps[map_name]['yamlPath'] = str(file_path)
                grouped_maps[map_name]['hasYaml'] = True

            elif file_path.suffix == '.pgm':
                grouped_maps[map_name]['pgmPath'] = str(file_path)
                grouped_maps[map_name]['hasPgm'] = True

            elif file_path.suffix == '.posegraph':
                grouped_maps[map_name]['posegraphPath'] = str(file_path)
                grouped_maps[map_name]['hasPosegraph'] = True

        maps = list(grouped_maps.values())
        maps.sort(key=lambda item: item['modifiedTime'], reverse=True)

        response.success = True
        response.message = json.dumps(maps)

        self.get_logger().info(f'Listed {len(maps)} saved map(s).')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MapManagerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
