import json,math,os,subprocess,sys,threading, time
import paho.mqtt.client as mqtt

name = sys.argv[1]                              # robot name
x, y = float(sys.argv[2]), float(sys.argv[3])   # start position in metres
job = None                                      # (goal, stop distance)
viewer = None                                   # map opened from here
MAP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "visualizer.py")
SPEED, TICK = 0.5, 0.2                          # metres/second, seconds

def send(kind, px=None, py=None):
    data = {"x": round(x if px is None else px, 2),
            "y": round(y if py is None else py, 2)}
    client.publish(f"robot/{name}/{kind}", json.dumps(data))

def on_connect(client, *args):
    client.subscribe(f"robot/{name}/goal")

def on_message(client, userdata, msg):
    global job
    goal = json.loads(msg.payload)
    job = (goal, 0.0)                           # go exactly to the goal
    print(f"\n{name}: going to help at {goal}")

def move():
    """Move if there is a job, and always report the position."""
    global x, y, job
    while True:
        time.sleep(TICK)
        current = job
        if current:
            goal, stop = current
            dx, dy = goal["x"] - x, goal["y"] - y
            distance = math.hypot(dx, dy)
            step = min(SPEED * TICK, max(distance - stop, 0))
            if step > 0:
                x += step * dx / distance
                y += step * dy / distance
            if distance - step <= stop + 1e-6:
                if job is current:
                    job = None
                send("pose")
                send("arrived")
                print(f"\n{name}: arrived at ({x:.2f}, {y:.2f})")
                continue
        send("pose")

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_connect = on_connect
client.on_message = on_message
client.connect("localhost", 1883)
client.loop_start()
threading.Thread(target=move, daemon=True).start()

print("Commands:  pose X Y | h (help) | open | close | q (quit)")
while True:
    words = input(f"{name}> ").lower().split()
    if not words:
        print(f"{name} is at ({x:.2f}, {y:.2f})")
    elif words == ["q"]:
        break
    elif words == ["open"]:
        if viewer and viewer.poll() is None:
            print("Map is already open")
        else:
            viewer = subprocess.Popen([sys.executable, MAP_FILE])
    elif words == ["close"]:
        client.publish("map/close", "close")
    elif words == ["h"]:
        job = None                              # stay here and wait
        send("pose")
        send("help")
    elif words[0] == "pose" and len(words) == 3:
        try:
            tx, ty = float(words[1]), float(words[2])
        except ValueError:
            print("Use numbers, for example: pose 8 6")
            continue
        if not (0 <= tx <= 10 and 0 <= ty <= 10):
            print("X and Y must be from 0 to 10")
            continue
        send("target", tx, ty)
        job = ({"x": tx, "y": ty}, 0.0)
    else:
        print("Unknown command. Use: pose X Y, h, open, close, or q")

