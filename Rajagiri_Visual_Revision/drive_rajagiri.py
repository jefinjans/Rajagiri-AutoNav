"""Load the rebuilt campus and open CARLA's keyboard driving client at the gate."""

import argparse
from pathlib import Path
import sys
from time import monotonic, sleep
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import carla

from validate_map import default_map_path, is_paved_map, is_satellite_map, is_wide_map


def ready_client(port, startup_timeout=75):
    deadline = monotonic() + startup_timeout
    while monotonic() < deadline:
        # Reconnect after a failed RPC during server startup.
        client = carla.Client("127.0.0.1", port)
        client.set_timeout(3)
        try:
            client.get_server_version()
            client.set_timeout(90)
            return client
        except RuntimeError:
            sleep(1)
    raise RuntimeError(f"CARLA did not become ready on port {port}")


class EntranceSpawnPoints:
    """Provide the stock keyboard client with a single deterministic spawn."""

    def __init__(self, waypoint):
        self.transform = waypoint.transform
        self.transform.location.z += 0.4
        self.calls = 0

    def get_spawn_points(self):
        self.calls += 1
        if self.calls > 2:
            raise RuntimeError("The campus entrance spawn point is occupied.")
        return [self.transform]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--carla-root", type=Path, default=Path("C:/AVT"))
    parser.add_argument("--map", type=Path, default=default_map_path())
    parser.add_argument("--port", type=int, default=2100)
    parser.add_argument("--startup-timeout", type=int, default=75,
                        help="Maximum seconds to wait for the CARLA server.")
    args = parser.parse_args()
    xodr = args.map.read_text(encoding="utf-8")
    root = ET.fromstring(xodr)
    entrance = root.find("./road[@id='3']")
    entrance_s = max(float(entrance.get("length")) / 2, float(entrance.get("length")) - 7)

    sys.path.insert(0, str(args.carla_root / "PythonAPI" / "examples"))
    import manual_control

    client = ready_client(args.port, args.startup_timeout)
    params = carla.OpendriveGenerationParameters(
        vertex_distance=0.5, max_road_length=50, wall_height=0,
        additional_width=0, smooth_junctions=True, enable_mesh_visibility=True)
    world = client.generate_opendrive_world(xodr, params)
    if is_satellite_map(root):
        from campus_scene import add_scene
        add_scene(client, world)
    if is_paved_map(root):
        from road_markings import paint_road_markings
        paint_road_markings(world, root)
    if is_wide_map(root):
        from road_markings import configure_driver_camera

        class CampusCamera(manual_control.CameraManager):
            def __init__(self, parent, hud, gamma):
                super().__init__(parent, hud, gamma)
                for sensor in self.sensors:
                    if sensor[0] == "sensor.camera.rgb":
                        configure_driver_camera(sensor[-1])

        manual_control.CameraManager = CampusCamera
        install_mission_controls(manual_control, world, args.map)
    waypoint = world.get_map().get_waypoint_xodr(3, -1, entrance_s)
    if waypoint is None:
        raise RuntimeError("CARLA could not find the inbound entrance lane.")
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(x=waypoint.transform.location.x, y=waypoint.transform.location.y, z=115),
        carla.Rotation(pitch=-90)))

    class CampusWorld(manual_control.World):
        def destroy(self):
            if hasattr(self, "crossings"):
                self.crossings.close()
            super().destroy()

        def restart(self):
            original = self.map
            if self.player is None:
                self.map = EntranceSpawnPoints(waypoint)
            try:
                super().restart()
            finally:
                self.map = original
            manual_control.pygame.display.set_caption("Rajagiri - Entrance Visual Preview")
            self.player.set_autopilot(False)
            print(f"Player {self.player.id} spawned on Rajagiri road 3, inbound lane -1.",
                  flush=True)

    manual_control.World = CampusWorld
    manual_control.game_loop(SimpleNamespace(
        host="127.0.0.1", port=args.port, width=1080, height=650,
        filter="vehicle.dodge.charger_2020", generation="All",
        rolename="rajagiri_manual_driver", gamma=2.2, autopilot=False, sync=is_wide_map(root)))


def install_mission_controls(manual_control, carla_world, map_path):
    from campus_autonomy import CampusMission, CampusCrossings, mission_paths
    from validate_map import verify

    roads, edges, _ = verify(map_path)
    paths = mission_paths(carla_world.get_map(),roads,edges)
    network = carla_world.get_map(), roads, edges
    pygame = manual_control.pygame
    button = pygame.Rect(802,610,262,30)
    # Use the campus mission in place of the stock Traffic Manager toggle.
    manual_control.K_p = -1

    class MissionHUD(manual_control.HUD):
        mode_text = "Manual"

        def render(self, display):
            super().render(display)
            pygame.draw.rect(display,(24,38,48),button,border_radius=5)
            caption = pygame.font.Font(None,21).render(
                f"{self.mode_text}  |  F6 to switch",True,(255,255,255))
            display.blit(caption,caption.get_rect(center=button.center))

    class MissionControls(manual_control.KeyboardControl):
        def __init__(self, world, start_in_autopilot):
            super().__init__(world,False)
            self.mission = CampusMission(paths)
            world.crossings = CampusCrossings()
            self.auto = self.switch_requested = False
            self.player_id = world.player.id

        def _is_quit_shortcut(self, key):
            if key == pygame.K_F6:
                self.switch_requested = True
            return super()._is_quit_shortcut(key)

        def parse_events(self, client, world, clock, sync_mode):
            clicked = any(e.button==1 and button.collidepoint(e.pos)
                          for e in pygame.event.get(pygame.MOUSEBUTTONUP))
            self.switch_requested = clicked
            self._autopilot_enabled = self.auto
            if super().parse_events(client,world,clock,sync_mode):
                return True
            if world.player.id != self.player_id:
                if self.auto:
                    world.player.set_autopilot(False)
                self.player_id = world.player.id
                self.mission = CampusMission(paths)
                self.auto = False
            elif self.switch_requested:
                if self.auto:
                    self.auto = False
                    world.player.apply_control(carla.VehicleControl(brake=1))
                    world.hud.notification("Manual driving")
                elif self.mission.rejoin(world.player.get_transform(), network):
                    self.auto = True
                    world.hud.notification(f"Autonomous: {self.mission.status}")
                else:
                    world.hud.notification("Align with the mission route to resume")
            now = carla_world.get_snapshot().timestamp.elapsed_seconds
            yield_to_crossing = world.crossings.update(carla_world, world.player, self.mission, now, self.auto)
            if self.auto and yield_to_crossing:
                tracking = self.mission.control(world.player.get_transform(), world.player.get_velocity().length(), now)
                world.player.apply_control(carla.VehicleControl(brake=1, steer=tracking.steer))
                self.mission.status = "Waiting for crossing"
            elif self.auto:
                if self.mission.status == "Waiting for crossing":
                    self.mission.status = "Returning via Auditorium loop" if self.mission.leg else "To bus bay"
                self.mission.tick(world.player,carla_world,now)
            world.hud.mode_text = self.mission.status if self.auto else "Manual"
            return False

    manual_control.HUD = MissionHUD
    manual_control.KeyboardControl = MissionControls


if __name__ == "__main__":
    main()

