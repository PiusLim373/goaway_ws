"""The agent's MQTT client against a real broker (skipped when none on 127.0.0.1:1883)."""

import json
import socket
import threading
import time
import uuid

from htxgrrt_robot_agent.robot_agent import build_mqtt_client
import paho.mqtt.client as mqtt
from paho.mqtt.packettypes import PacketTypes
from paho.mqtt.properties import Properties
import pytest

HOST, PORT = '127.0.0.1', 1883


def broker_up():
    try:
        with socket.create_connection((HOST, PORT), timeout=0.5):
            return True
    except OSError:
        return False


pytestmark = pytest.mark.skipif(not broker_up(), reason='no MQTT broker on 127.0.0.1:1883')


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def publisher():
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                    client_id=f'test_c2_{uuid.uuid4().hex[:8]}', protocol=mqtt.MQTTv5)
    c.connect(HOST, PORT)
    c.loop_start()
    return c


def send_pause(pub, robot_id):
    props = Properties(PacketTypes.PUBLISH)
    props.MessageExpiryInterval = 10
    body = json.dumps({'request_id': uuid.uuid4().hex, 'paused': True})
    info = pub.publish(f'htxgrrt/v1/{robot_id}/cmd/pause', body, qos=1, properties=props)
    info.wait_for_publish(2)


def start(robot_id, got):
    subscribed = threading.Event()
    client = build_mqtt_client(robot_id, got.append, on_subscribed=subscribed.set)
    client.connect_async(HOST, PORT, keepalive=10, clean_start=True)
    client.loop_start()
    assert subscribed.wait(5), 'agent client never subscribed'
    return client


def test_stale_command_never_runs():
    robot_id = f'test_{uuid.uuid4().hex[:8]}'
    got = []
    agent = start(robot_id, got)
    agent.disconnect()
    agent.loop_stop()

    pub = publisher()
    send_pause(pub, robot_id)
    agent = start(robot_id, got)
    time.sleep(2.0)
    assert got == []

    send_pause(pub, robot_id)
    assert wait_for(lambda: len(got) == 1)
    time.sleep(0.5)
    assert len(got) == 1
    assert got[0].topic == f'htxgrrt/v1/{robot_id}/cmd/pause'
    agent.disconnect()
    agent.loop_stop()
    pub.disconnect()
    pub.loop_stop()
