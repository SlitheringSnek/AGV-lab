#!/usr/bin/python3
# -*- coding: utf-8 -*-
from amsagv.graph_gen import tag_map, tag_dets

class Planning(object):
    def __init__(self):
        pass

    def find_path(self, start_id, goal_id):
        '''Find the shortest path
    
        Inputs:
          start_id - Id of the start tag.
          goal_id  - Id of the goal tag.
            
        Outputs:
          path - A list of ordered tags that lead from the start tag to the goal tag
                 (including start and goal tag) or an empty list if path is not found.
        '''
        path = []

        if start_id not in tag_map or goal_id not in tag_map:
            return path

        # Heuristic h(n): straight-line (Euclidean) distance from tag n to the goal tag.
        # A straight line is never longer than the real line, so A* stays optimal.
        def h(tag_id):
            xa, ya = tag_dets[tag_id][0:2]
            xb, yb = tag_dets[goal_id][0:2]
            return ((xa - xb)**2 + (ya - yb)**2)**0.5

        # Open list rows: [tag_id, g, f = g + h, previous tag_id]
        #   g ... distance travelled from the start to this tag along the line
        #   f ... g plus the predicted remaining distance to the goal
        open_list = []
        open_list.append([start_id, 0.0, h(start_id), None])
        # Closed list: tag_id -> previous tag_id (tags that are already final)
        closed = {}

        while open_list:
            open_list.sort(key=lambda x: x[2])  # smallest f first
            node, g, f, prev = open_list.pop(0)
            closed[node] = prev

            if node == goal_id:
                # Walk back through the previous tags to rebuild the path
                while node is not None:
                    path.append(node)
                    node = closed[node]
                path.reverse()
                return path

            # tag_map[node] = (left_id, left_dist, right_id, right_dist[, straight_id, straight_dist])
            links = tag_map[node]
            for i in range(0, len(links), 2):
                nxt, dist = links[i], links[i + 1]
                if nxt == 0 or nxt in closed:  # 0 = no link in this direction
                    continue
                g_new = g + dist
                # Is this tag already in the open list?
                row = next((r for r in open_list if r[0] == nxt), None)
                if row is None:
                    open_list.append([nxt, g_new, g_new + h(nxt), node])
                elif g_new < row[1]:
                    # Found a shorter way to this tag -> update its row
                    row[1] = g_new
                    row[2] = g_new + h(nxt)
                    row[3] = node

        return path  # goal not reachable -> empty list

    def generate_actions(self, path):
        '''Generate a list of actions for given path
    
        Inputs:
          path - A list of ordered tags that lead from the start tag to the goal tag
                 (including start and goal tag) or an empty list if path is not found.

        Outputs:
          actions - A list of actions the AGV need to execute in order to reach the goal tag
                    from the start tag or an empty list if no action is required/possible.
        '''
        actions = []

        # Position in the tag_map tuple -> which edge of the line the AGV must follow
        # to take that branch at the next split.
        names = {0: 'left', 2: 'right', 4: 'straight'}

        for a, b in zip(path[:-1], path[1:]):
            links = tag_map[a]
            for i in range(0, len(links), 2):
                if links[i] == b:
                    # (which way to go, tag we will reach next, distance to that tag)
                    actions.append((names[i], b, links[i + 1]))
                    break
            else:
                print('Error! No link from tag {} to tag {}.'.format(a, b))
                return []

        return actions



if __name__ == '__main__':
    planning = Planning()
    path = planning.find_path(2, 12)
    print(path)
    actions = planning.generate_actions(path)
    print(actions)
