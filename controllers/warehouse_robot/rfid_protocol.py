"""RFID + two-way shelf handshake helper for warehouse_robot.py.

Add the devices below to ROBOT0 in the world:
  Emitter { name "rfid_tag" channel 20 range 1.2 }
  Receiver { name "shelf_handshake" channel 21 }

The existing fleet Emitter/Receiver on channels 1/2 can remain unchanged.
"""
import json

RFID_CHANNEL = 20
SHELF_REPLY_CHANNEL = 21
RFID_RANGE = 1.2


def send_rfid_tag(emitter, robot_id, shelf_id):
    emitter.send(json.dumps({
        "type": "RFID_TAG",
        "robot": robot_id,
        "shelf": shelf_id,
    }).encode("utf-8"))


def wait_for_rfid_ack(receiver, robot_id, shelf_id):
    while receiver.getQueueLength() > 0:
        try:
            msg = json.loads(receiver.getData().decode("utf-8"))
        except Exception:
            receiver.nextPacket()
            continue
        receiver.nextPacket()
        if (msg.get("type") == "RFID_ACK" and
                msg.get("robot") == robot_id and
                msg.get("shelf") == shelf_id):
            return True
    return False


def send_pickup_confirm(emitter, robot_id, shelf_id):
    emitter.send(json.dumps({
        "type": "PICKUP_CONFIRM",
        "robot": robot_id,
        "shelf": shelf_id,
    }).encode("utf-8"))
