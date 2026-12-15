"""Capture the entrance sequence from the isolated preview world."""
from pathlib import Path
from queue import Queue
import carla
from drive_rajagiri import ready_client
from campus_scene import add_scene
from road_markings import paint_road_markings,configure_driver_camera
from validate_map import default_map_path
import xml.etree.ElementTree as ET

def capture():
    client=ready_client(2100,120)
    xodr=default_map_path().read_text()
    w=client.generate_opendrive_world(xodr,carla.OpendriveGenerationParameters(vertex_distance=.5,max_road_length=50,wall_height=0,additional_width=0))
    add_scene(client,w)
    paint_road_markings(w,ET.fromstring(xodr))
    weather=carla.WeatherParameters.ClearNoon
    weather.sun_altitude_angle=38
    weather.sun_azimuth_angle=125
    w.set_weather(weather)
    m=w.get_map()
    gate=m.get_waypoint_xodr(3,-1,1).transform
    views=[]
    def view(label,base,offset,turn=0,pitch=0):
        p=base.transform(carla.Location(x=offset,z=1.85))
        views.append((label,carla.Transform(p,carla.Rotation(yaw=base.rotation.yaw+turn,pitch=pitch))))
    view("01-gate",gate,-13,0,9)
    view("02-inside",gate,2)
    view("03-island",gate,8)
    view("04-entry",gate,10,-28)
    for label,s,angle in (("05-exit",1,0),("06-left",18,-36),("07-right",23,32),("08-avenue",32,0)):
        view(label,m.get_waypoint_xodr(4,1,s).transform,0,angle)
    out=Path(__file__).parent/"Entrance_Preview"
    out.mkdir(exist_ok=True)
    bp=w.get_blueprint_library().find("sensor.camera.rgb")
    configure_driver_camera(bp)
    for key,value in (("image_size_x","900"),("image_size_y","720"),("fov","78")):
        bp.set_attribute(key,value)
    for name,pose in views:
        cam=w.spawn_actor(bp,pose)
        try:
            q=Queue(0);cam.listen(q.put)
            for _ in range(12): frame=q.get(timeout=25)
            frame.save_to_disk(str(out/(name+".png")))
        finally:
            cam.stop();cam.destroy()
        print(name,flush=True)
if __name__=="__main__":
    capture()
