import json
import os
import time

import paho.mqtt.client as mqtt


def connect(name, subs=(), on_message=None):
    """Connect (retrying until the broker is up), subscribe on every (re)connect, start the network thread."""
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=name)  # paho 2.x
    except AttributeError:
        c = mqtt.Client(client_id=name)  # paho 1.x

    def on_connect(cl, *_):
        for s in subs:
            cl.subscribe(s)

    c.on_connect = on_connect
    if on_message:
        c.on_message = on_message
    while True:
        try:
            c.connect(os.environ.get("MQTT_HOST", "127.0.0.1"), 1883, 30)
            break
        except OSError:
            time.sleep(0.5)
    c.loop_start()
    return c


def pub(c, topic, obj, retain=False):
    c.publish(topic, obj if isinstance(obj, (str, bytes)) else json.dumps(obj), qos=1, retain=retain)
