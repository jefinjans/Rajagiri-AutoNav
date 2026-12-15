"""Follow the gate–bus bay–Auditorium loop mission in the Rajagiri simulator."""

import random
from math import radians
from heapq import heappop, heappush
from math import atan2, ceil, degrees, hypot, sqrt

import carla

from generate_satellite_campus import xy
from validate_map import number


def lane_route(roads, edges, start, finish):
    queue = [(0, start, [start])]
    visited = set()
    while queue:
        cost, lane, path = heappop(queue)
        if lane == finish:
            return path
        if lane in visited:
            continue
        visited.add(lane)
        for successor in edges[lane]:
            heappush(queue, (cost + number(roads[successor[0]], "length"),
                             successor, path + [successor]))
    raise ValueError(f"No directed lane route from {start} to {finish}")


def lane_points(carla_map, roads, route, start_s, end_s):
    for i, (road, lane) in enumerate(route):
        length = number(roads[road], "length")
        first, last = (0.08, length - 0.08) if lane > 0 else (length - 0.08, 0.08)
        first = start_s if i == 0 else first
        last = end_s if i == len(route)-1 else last
        steps = max(1, ceil(abs(last-first)/0.3))
        for k in range(steps+1):
            wp = carla_map.get_waypoint_xodr(road,lane,first+(last-first)*k/steps)
            yield wp.transform.location


def bay_point(x, y):
    p = xy((x,y))
    return carla.Location(p.real,-p.imag,0)


def curve(a,b,c,d):
    steps = max(2,ceil((a.distance(b)+b.distance(c)+c.distance(d))/0.28))
    for k in range(1,steps+1):
        t = k/steps
        yield a*((1-t)**3)+b*(3*t*(1-t)**2)+c*(3*t*t*(1-t))+d*(t**3)


def mission_paths(carla_map, roads, edges):
    outbound = lane_route(roads, edges, (3,-1), (25,1))
    inbound = [(25,1)]
    for waypoint in ((30,1),(32,1),(29,1),(35,-1),(3,1)):
        inbound.extend(lane_route(roads,edges,inbound[-1],waypoint)[1:])
    entrance_length = number(roads[3],"length")
    approach = list(lane_points(carla_map,roads,outbound,entrance_length/2,29))
    back = list(lane_points(carla_map,roads,inbound,53,entrance_length-1.1))
    entry = carla_map.get_waypoint_xodr(25,1,29).transform
    exit_pose = carla_map.get_waypoint_xodr(25,1,53).transform
    park = bay_point(1609,557)
    bend = bay_point(1570,533)
    approach.extend(curve(approach[-1],approach[-1]+entry.get_forward_vector()*6,
                          bay_point(1548,534),bend))
    approach.extend(curve(bend,bay_point(1590,532),bay_point(1609,541),park))
    leave = bay_point(1575,582)
    departure = [park,*curve(park,bay_point(1609,578),bay_point(1593,587),leave)]
    merge = bay_point(1514,548)
    departure.extend(curve(leave,bay_point(1556,577),bay_point(1534,543),merge))
    departure.extend(curve(merge,bay_point(1498,552),
                           back[0]-exit_pose.get_forward_vector()*4,back[0]))
    return approach, departure+back[1:]


def heading(a,b):
    return degrees(atan2(b.y-a.y,b.x-a.x))


def error_angle(target, actual):
    return (target-actual+180)%360-180


def speed_profile(path):
    limits = [60/3.6] * len(path)
    limits[-1] = .55
    for i in range(len(path)-2,-1,-1):
        a,b,c = path[max(0,i-8)],path[i],path[min(len(path)-1,i+8)]
        span = (a.distance(b)+b.distance(c))/2
        if min(a.distance(b), b.distance(c)) > .1:
            bend = abs(radians(error_angle(heading(b,c),heading(a,b))))
            limits[i] = min(limits[i],sqrt(2.4*span/max(.001,bend)))
        limits[i] = min(limits[i],sqrt(limits[i+1]**2 + 5*b.distance(path[i+1])))
    return limits


class CampusMission:
    """Track one route stage at a time and hold the car at each destination."""

    def __init__(self, paths):
        self.paths = paths
        self.limits = speed_profile(paths[0])
        self.leg = self.index = 0
        self.parked_at = None
        self.obstacle_range = 0.0
        self.status = "To bus bay"

    def rejoin(self, pose, network=None):
        path = self.paths[self.leg]
        p = carla.Location(pose.location.x, pose.location.y, 0)
        if self.parked_at is not None and p.distance(path[-1]) < .8:
            return True
        nearby = [i for i in range(len(path)-1)
                  if p.distance(path[i]) < 2.1 and
                  abs(error_angle(heading(path[i],path[i+1]),pose.rotation.yaw)) < 75]
        if nearby:
            self.index = min(nearby, key=lambda i:p.distance(path[i]))
        elif network:
            cmap, roads, edges = network
            wp = cmap.get_waypoint(p)
            if (not wp or wp.transform.location.distance(p) > wp.lane_width/2 + .8
                    or abs(error_angle(wp.transform.rotation.yaw, pose.rotation.yaw)) > 85):
                return False
            transition = []
            outer = cmap.get_waypoint_xodr(wp.road_id,2,wp.s) if wp.lane_id == 1 else None
            if outer is not None:
                for step in range(41):
                    outer = cmap.get_waypoint_xodr(wp.road_id,2,wp.s)
                    fraction = step/40
                    blend = fraction**2 * (3-2*fraction)
                    transition.append(wp.transform.location*(1-blend) + outer.transform.location*blend)
                    if step < 40:
                        options = [w for w in wp.next(.3) if w.lane_id == 1]
                        if not options:
                            return False
                        wp = options[0]
                wp = outer
            source = (wp.road_id, wp.lane_id)
            # Connect to a forward point on the current mission using legal lane links.
            joins = sorted(range(0,len(path)-1,10), key=lambda i:p.distance(path[i]))
            for i in joins:
                dest = cmap.get_waypoint(path[i])
                if not dest or dest.transform.location.distance(path[i]) > .6:
                    continue
                target = (dest.road_id,dest.lane_id)
                if target == source and (dest.s-wp.s)*wp.lane_id < 0:
                    continue
                try:
                    route = lane_route(roads,edges,source,target)
                except (ValueError,KeyError):
                    continue
                prefix = list(lane_points(cmap,roads,route,wp.s,dest.s))
                self.paths = list(self.paths)
                self.paths[self.leg] = transition + prefix + path[i+1:]
                self.index = 0
                break
            else:
                return False
        else:
            return False
        self.parked_at = None
        self.obstacle_range = 0
        self.status = "Returning via Auditorium loop" if self.leg else "To bus bay"
        self.limits = speed_profile(self.paths[self.leg])
        return True

    def control(self, pose, speed, now):
        stop = carla.VehicleControl(brake=1)
        if self.status in ("At main gate","Off route"):
            return stop
        if self.status == "Obstacle detected":
            self.status = "Returning via Auditorium loop" if self.leg else "To bus bay"
        if self.parked_at is not None:
            if now-self.parked_at < 4:
                return stop
            if not self.leg:
                self.leg, self.index, self.parked_at = 1, 0, None
                self.status = "Returning via Auditorium loop"
                self.limits = speed_profile(self.paths[1])
        path = self.paths[self.leg]
        p = carla.Location(pose.location.x,pose.location.y,0)
        window = range(max(0,self.index-2),min(len(path),self.index+18))
        self.index = max(self.index,min(window,key=lambda i:p.distance(path[i])))
        if p.distance(path[self.index]) > 2.2:
            self.status = "Off route"
            return stop
        remaining = (len(path)-1-self.index)*0.28
        end_gap = p.distance(path[-1])
        if remaining < 1.4 and end_gap < .7:
            if speed < .22:
                if self.leg:
                    self.status = "At main gate"
                else:
                    self.status = "Parked"
                    self.parked_at = now
            return stop
        target = min(len(path)-1,self.index+1)
        while target < len(path)-1 and p.distance(path[target]) < max(2.8,speed*.55):
            target += 1
        angle = error_angle(heading(p,path[target]),pose.rotation.yaw)
        steer = max(-.8,min(.8,angle/34))
        speed_target = min(self.limits[self.index],max(.55,sqrt(1.7*max(remaining,end_gap if remaining<2 else 0))))
        diff = speed_target-speed
        return carla.VehicleControl(steer=steer,throttle=max(0,min(.9,.13+.26*diff)),
                                    brake=max(0,min(1,-.5*(diff+.12))))

    def tick(self, vehicle, world, now):
        pose = vehicle.get_transform()
        speed = vehicle.get_velocity().length()
        control = self.control(pose,speed,now)
        if control.throttle > 0:
            # A short forward clearance check guards the scripted route when
            # a vehicle or scenery is in the lane immediately ahead.
            box = vehicle.bounding_box
            front = box.location.x + box.extent.x
            # Keep checking the original stopping distance as the car slows.
            clearance = max(self.obstacle_range, 1.0 + speed*0.55)
            distance = front + clearance
            for side in (-.85,0,.85):
                start = pose.transform(carla.Location(x=front+.1,y=side,z=.85))
                end = pose.transform(carla.Location(x=distance,y=side,z=.85))
                if world.cast_ray(start,end):
                    self.obstacle_range = clearance
                    self.status = "Obstacle detected"
                    control = carla.VehicleControl(brake=1)
                    break
            else:
                self.obstacle_range = 0.0
        vehicle.apply_control(control)

class CampusCrossings:
    """Move one simulated road user across the route at a time."""

    def __init__(self):
        self.actor = None
        self.next_time = 3
        self.traffic_car = None
        self.traffic_waypoint = None

    def drive_traffic(self, world, player):
        if self.traffic_car is None:
            cmap = world.get_map()
            wp = cmap.get_waypoint_xodr(random.randint(20,23),2,4)
            if wp is None or wp.transform.location.distance(player.get_location()) < 10:
                return
            pose = wp.transform
            pose.location.z += .35
            self.traffic_car = world.try_spawn_actor(world.get_blueprint_library().find("vehicle.tesla.model3"),pose)
            if self.traffic_car is None:
                return
            self.traffic_waypoint = wp
        car = self.traffic_car
        pose = car.get_transform()
        wp = self.traffic_waypoint
        if pose.location.distance(wp.transform.location) < 3.6:
            choices = [w for w in wp.next(2) if w.lane_id == 2]
            if choices:
                self.traffic_waypoint = wp = choices[0]
        angle = error_angle(heading(pose.location,wp.transform.location),pose.rotation.yaw)
        delta = player.get_location()-pose.location
        forward = pose.get_forward_vector()
        ahead = delta.x*forward.x+delta.y*forward.y
        lateral = abs(delta.y*forward.x-delta.x*forward.y)
        speed = car.get_velocity().length()
        blocked = 0 < ahead < 8 and lateral < 2.5
        car.apply_control(carla.VehicleControl(steer=max(-.8,min(.8,angle/32)),
                          throttle=0 if blocked else max(0,min(.45,.18+.3*(4-speed))),
                          brake=1 if blocked else max(0,min(1,(speed-4.3)*.4))))

    def close(self):
        if self.traffic_car is not None:
            self.traffic_car.destroy()
            self.traffic_car = None
        if self.actor is not None:
            self.actor.destroy()
            self.actor = None

    def update(self, world, vehicle, mission, now, enabled):
        self.drive_traffic(world, vehicle)
        if self.actor is None:
            if (not enabled or now < self.next_time or mission.parked_at is not None
                    or mission.status in ("Off route", "At main gate")):
                return False
            path = mission.paths[mission.leg]
            i = mission.index
            ahead = max(12, vehicle.get_velocity().length()**2/8 + 9)
            j = i
            while j+1 < len(path) and path[j].distance(path[i]) < ahead:
                j += 1
            if j+10 >= len(path) or abs(error_angle(heading(path[j],path[j+8]),
                                                     heading(path[i],path[j]))) > 12:
                return False
            self.center = path[j]
            yaw = heading(path[j],path[j+8]) + random.choice((-90,90))
            self.rotation = carla.Rotation(yaw=yaw)
            self.direction = self.rotation.get_forward_vector()
            self.height = .95
            self.start = self.center - self.direction*5 + carla.Location(z=self.height)
            catalog = world.get_blueprint_library()
            bp = random.choice(catalog.filter("walker.pedestrian.*"))
            self.actor = world.try_spawn_actor(bp,carla.Transform(self.start,self.rotation))
            self.next_time = now + 2
            if self.actor is None:
                return False
            self.actor.set_simulate_physics(False)
            self.started = now
        travel = (now-self.started)*1.35
        if travel >= 12:
            self.actor.destroy()
            self.actor = None
            self.next_time = now + random.uniform(16,29)
            return False
        self.actor.set_transform(carla.Transform(self.start+self.direction*travel,self.rotation))
        return travel < 7 and vehicle.get_location().distance(self.center) < 48
