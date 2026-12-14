import pprint
import random
import json

# Target: 3 robots, 4 rocks, percentage of states that are solvable, how many steps compared to number of rocks

map_nodes = {
    "X": {"target": False, "roads": {"Loop": "left", "Loop": "right", "Target1": "right", "Target2": "right"}},
    "T1": {"target": True, "roads": {"InterTarget": "right", "Target1": "left"}},
    "T2": {"target": True, "roads": {"InterTarget": "right", "Target2": "left"}},
}

map_roads = {
    "Loop": {"left": "X", "right": "X", "colinear": {"left": "Target1", "right": "Target2"}},
    "Target1": {"left": "T1", "right": "X", "colinear": {"left": "InterTarget", "right": "Loop"}},
    "Target2": {"left": "T2", "right": "X", "colinear": {"left": "Loop", "right": "InterTarget"}},
    "InterTarget": {"left": "T1", "right": "T2", "colinear": {"left": "Target1", "right": "Target2"}},
}

robots = {"B1", "B2"}
blocks = {"K1", "K2"}

object_positions = {
    "K1": {"type": "block"},
    "B1": {"type": "robot"},
    "K2": {"type": "block"},
    "B2": {"type": "robot"},
}

def update_object_positions_from_road(road_id, road_content):
    count = 0
    for pos in range(len(road_content)):
        count += 1
        object_id = road_content[pos]
        object_positions[object_id]["road_id"] = road_id
        object_positions[object_id]["road_pos"] = pos
        object_positions[object_id]["node_id"] = None
    return count

def update_object_positions_from_node(node_id, object_id):
    count = 0
    if object_id is not None:
        count += 1
        object_positions[object_id]["road_id"] = None
        object_positions[object_id]["road_pos"] = None
        object_positions[object_id]["node_id"] = node_id
    return count

def update_object_positions_from_state(state):
    count = 0
    for road_id, road_content in state["road_content"].items():
        count += update_object_positions_from_road(road_id, road_content)
    for node_id, object_id in state["node_content"].items():
        count += update_object_positions_from_node(node_id, object_id)
    if count != len(object_positions):
        print("oh no")

def move_object_from_road_to_node(object_id, direction, state):
    object_position = object_positions[object_id]
    road_id = object_position["road_id"]
    road_content = state["road_content"][road_id]
    if direction == "left":
        road_content.pop(0)
    if direction == "right":
        road_content.pop()
    node_id = map_roads[road_id][direction]
    state["node_content"][node_id] = object_id
    update_object_positions_from_node(node_id, object_id)
    update_object_positions_from_road(road_id, road_content)

def move_object_from_node_to_road(object_id, road_id, direction, state):
    object_position = object_positions[object_id]
    node_id = object_position["node_id"]
    state["node_content"][node_id] = None
    road_content = state["road_content"][road_id]
    if direction == "left":
        road_content.insert(0, object_id)
    if direction == "right":
        road_content.append(object_id)
    update_object_positions_from_road(road_id, road_content)

def move_road(robot_id, direction, state):
    robot_position = object_positions[robot_id]
    road_id = robot_position["road_id"]
    road_topology = map_roads[road_id]
    road_position = robot_position["road_pos"]
    road_content = state["road_content"][road_id]

    if direction == "left":
        first_index = 0
        second_index = 1
    if direction == "right":
        first_index = len(road_content) - 1
        second_index = len(road_content) - 2

    node_id = road_topology[direction]
    if road_position == first_index:
        existing_node_object_id = state["node_content"][node_id]
        if existing_node_object_id is not None:
            existing_node_object = object_positions[existing_node_object_id]
            if existing_node_object_id not in blocks:
                return
            colinear_road_id = road_topology["colinear"][direction]
            move_object_from_node_to_road(existing_node_object_id, colinear_road_id, direction, state)
        move_object_from_road_to_node(robot_id, direction, state)
    if road_position == second_index:
        if state["node_content"][node_id] is not None:
            return
        block_id = road_content[first_index]
        block_details = object_positions[block_id]
        if block_id not in blocks:
            return
        move_object_from_road_to_node(block_id, direction, state)

def move_node(robot_id, road_id, state):
    robot_position = object_positions[robot_id]
    node_id = robot_position["node_id"]
    node_topology = map_nodes[node_id]
    direction = node_topology["roads"][road_id]
    move_object_from_node_to_road(robot_id, road_id, direction, state)

def state_is_solved(state):
    for node_id, node_content in state["node_content"].items():
        if map_nodes[node_id]["target"]:
            if node_content is None:
                return False
            if node_content not in blocks:
                return False
    return True

def move(action, state):
    robot_id = action["robot_id"]
    position = object_positions[robot_id]
    if action["type"] == "road":
        if position["road_id"] is not None:
            move_road(robot_id, action["direction"], state)
    if action["type"] == "node":
        if position["node_id"] is not None:
            move_node(robot_id, action["road_id"], state)

def create_empty_state():
    state = {"road_content": {}, "node_content": {}}
    for node_id in map_nodes.keys():
        state["node_content"][node_id] = None
    for road_id in map_roads.keys():
        state["road_content"][road_id] = []
    return state

def add_object_to_random_location(object_id, state):
    locations = list(map_roads.keys()) + list(key for key in map_nodes.keys() if state["node_content"][key] is None)
    location_id = random.choice(locations)
    if location_id in map_roads.keys():
        road_content = state["road_content"][location_id]
        road_content.append(object_id)
    if location_id in map_nodes.keys():
        state["node_content"][location_id] = object_id

def create_random_state():
    state = create_empty_state()
    for object_id in object_positions.keys():
        add_object_to_random_location(object_id, state)
    update_object_positions_from_state(state)
    return state

def create_game_state():
    state = create_empty_state()
    state["road_content"]["Loop"] = ["K1", "B1", "K2", "B2"]
    update_object_positions_from_state(state)
    return state

def create_random_action():
    robot_id = random.choice(list(robots))
    robot_position = object_positions[robot_id]
    node_id = robot_position["node_id"]
    if node_id is not None:
        road_id = random.choice(list(map_nodes[node_id]["roads"].keys()))
        return {"robot_id": robot_id, "type": "node", "road_id": road_id}
    if robot_position["road_id"] is not None:
        direction = random.choice(("left", "right"))
        return {"robot_id": robot_id, "type": "road", "direction": direction}

results = {}
for i in range(100000):
    state = create_random_state()
    state_hash = json.dumps(state, sort_keys=True)
    if state_hash not in results:
        results[state_hash] = {"action": None, "moves_to_complete": None}
    result = results[state_hash]

    action = create_random_action()
    move(action, state)
    next_state_hash = json.dumps(state, sort_keys=True)
    if next_state_hash not in results:
        results[next_state_hash] = {"action": None, "moves_to_complete": None}
    next_result = results[next_state_hash]
        
    if state_is_solved(state):
        next_result["moves_to_complete"] = 0

    if next_result["moves_to_complete"] is not None:
        result["action"] = action
        result["moves_to_complete"] = next_result["moves_to_complete"] + 1

total_states = len(results)
solveable = sum(1 for result in results.values() if result['moves_to_complete'] is not None)
solved = sum(1 for result in results.values() if result['moves_to_complete'] == 0)

print(f"Total states examined: {len(results)}")
print(f"Completion states: {solved}")
print(f"Solveable situations: {solveable}")

