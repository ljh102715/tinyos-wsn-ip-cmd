#include "AM.h"
#include "my_packet.h"

module SensorNodeC {
  uses interface Boot;
  uses interface Leds;

  uses interface SplitControl as AMControl;
  uses interface AMPacket;
  uses interface Receive as RadioReceive;
  uses interface AMSend;
  uses interface Packet;
  uses interface TimeSyncInfo;

  uses interface Read<uint16_t> as Temperature;
  uses interface Read<uint16_t> as Battery;

  uses interface GlobalTime<TMilli>;
}
implementation {

  enum {
    RESP_QUEUE_LEN = 8
  };

  message_t respQueue[RESP_QUEUE_LEN];

  uint8_t qHead = 0;
  uint8_t qTail = 0;
  uint8_t qSize = 0;

  bool radioReady = FALSE;
  bool radioBusy  = FALSE;
  bool sensorBusy = FALSE;

  uint8_t ledState = 0;

  my_packet_t pendingReq;

  task void sendNextRespTask();

  am_addr_t myAddr() {
//    return call AMPacket.address();
      return TOS_NODE_ID;
  }

  void applyLed(uint8_t mask) {
    ledState = mask & 0x07;

    /*
     * LED bit mapping:
     * red   = 4
     * green = 2
     * blue  = 1
     *
     * TelosB Leds:
     * led0 = red
     * led1 = green
     * led2 = blue
     */
    if (ledState & 4) {
      call Leds.led0On();
    }
    else {
      call Leds.led0Off();
    }

    if (ledState & 2) {
      call Leds.led1On();
    }
    else {
      call Leds.led1Off();
    }

    if (ledState & 1) {
      call Leds.led2On();
    }
    else {
      call Leds.led2Off();
    }
  }

  bool enqueueResponse(my_packet_t* req, uint16_t value, uint32_t timeValue, uint8_t status) {
    uint8_t slot = 0;
    bool ok = TRUE;
    bool kick = FALSE;
    my_packet_t* out;

    atomic {
      if (qSize >= RESP_QUEUE_LEN) {
        ok = FALSE;
      }
      else {
        slot = qHead;
        qHead = (qHead + 1) % RESP_QUEUE_LEN;
        qSize++;

        if (radioReady && !radioBusy) {
          radioBusy = TRUE;
          kick = TRUE;
        }
      }
    }

    if (!ok) {
      return FALSE;
    }

    call Packet.clear(&respQueue[slot]);

    out = (my_packet_t*)call Packet.getPayload(&respQueue[slot],
                                              sizeof(my_packet_t));
    if (out == NULL) {
      return FALSE;
    }

    out->msg_type   = MSG_CMD_RESP;
    out->cmd        = req->cmd;
    out->seq_num    = req->seq_num;
    out->src        = myAddr();
    out->target     = req->target;
    out->value      = value;
    out->status     = status;
    out->time_value = timeValue;

    if (kick) {
      post sendNextRespTask();
    }

    return TRUE;
  }

  event void Boot.booted() {
    /*
     * 부팅 시 실제 AM address LED로 표시.
     */
    applyLed(myAddr() & 0x07);

    call AMControl.start();
  }

  event void AMControl.startDone(error_t err) {
    bool kick = FALSE;

    if (err == SUCCESS) {
      atomic {
        radioReady = TRUE;

        if (qSize > 0 && !radioBusy) {
          radioBusy = TRUE;
          kick = TRUE;
        }
      }

      if (kick) {
        post sendNextRespTask();
      }
    }
    else {
      call AMControl.start();
    }
  }

  event void AMControl.stopDone(error_t err) { }

  event message_t* RadioReceive.receive(message_t* msg, void* payload, uint8_t len) {
    my_packet_t* req;
    am_addr_t addr;

    if (len != sizeof(my_packet_t)) {
      return msg;
    }

    req = (my_packet_t*)payload;

    if (req->msg_type != MSG_CMD_REQ) {
      return msg;
    }

    addr = myAddr();

    /*
     * TOS_NODE_ID말고 실제 AM address 기준으로 target 확인.
     */
    if (req->target != addr && req->target != AM_BROADCAST_ADDR) {
      return msg;
    }

    switch (req->cmd) {
      case CMD_GET_LED:
        enqueueResponse(req, ledState, 0, STATUS_OK);
        break;

      case CMD_SET_LED:
        applyLed((uint8_t)req->value);
        enqueueResponse(req, ledState, 0, STATUS_OK);
        break;

      case CMD_GET_VOLTAGE:
        if (sensorBusy) {
          enqueueResponse(req, 0, 0, STATUS_BUSY);
        }
        else {
          pendingReq = *req;
          sensorBusy = TRUE;

          if (call Battery.read() != SUCCESS) {
            sensorBusy = FALSE;
            enqueueResponse(req, 0, 0, STATUS_ERROR);
          }
        }
        break;

      case CMD_GET_TEMP:
        if (sensorBusy) {
          enqueueResponse(req, 0, 0, STATUS_BUSY);
        }
        else {
          pendingReq = *req;
          sensorBusy = TRUE;

          if (call Temperature.read() != SUCCESS) {
            sensorBusy = FALSE;
            enqueueResponse(req, 0, 0, STATUS_ERROR);
          }
        }
        break;

      case CMD_GET_CHANNEL:
        enqueueResponse(req, CC2420_DEF_CHANNEL, 0, STATUS_OK);
        break;

      case CMD_GET_TX_POWER:
        enqueueResponse(req, APP_TX_POWER, 0, STATUS_OK);
        break;

      case CMD_GET_LOCALTIME: {
        uint32_t localTime;

        localTime = call GlobalTime.getLocalTime();
        enqueueResponse(req, 0, localTime, STATUS_OK);
        break;
      }

      case CMD_GET_GLOBALTIME: {
        uint32_t globalTime;
        error_t result;

        globalTime = call GlobalTime.getLocalTime();
        result = call GlobalTime.local2Global(&globalTime);

        if (result == SUCCESS) {
          enqueueResponse(req, 1, globalTime, STATUS_OK);
        }
        else {
          /*
           * value=0 means FTSP not valid yet.
           * time_value still carries local time for debugging.
           */
          enqueueResponse(req, 0, globalTime, STATUS_ERROR);
        }

        break;
      }

      case CMD_GET_FTSP_VALID: {
        uint32_t globalTime;
        error_t result;

        globalTime = call GlobalTime.getLocalTime();
        result = call GlobalTime.local2Global(&globalTime);

        if (result == SUCCESS) {
          enqueueResponse(req, 1, globalTime, STATUS_OK);
        }
        else {
          enqueueResponse(req, 0, globalTime, STATUS_ERROR);
        }

        break;
      }

      case CMD_GET_FTSP_ROOT: {
        uint16_t root;

        root = call TimeSyncInfo.getRootID();

        enqueueResponse(req, root, 0, STATUS_OK);
        break;
      }

      default:
        enqueueResponse(req, 0, 0, STATUS_UNKNOWN_CMD);
        break;
    }

    return msg;
  }

  event void Battery.readDone(error_t result, uint16_t data) {
    sensorBusy = FALSE;

    if (result == SUCCESS) {
      enqueueResponse(&pendingReq, data, 0, STATUS_OK);
    }
    else {
      enqueueResponse(&pendingReq, 0, 0, STATUS_ERROR);
    }
  }

  event void Temperature.readDone(error_t result, uint16_t data) {
    sensorBusy = FALSE;

    if (result == SUCCESS) {
      enqueueResponse(&pendingReq, data, 0, STATUS_OK);
    }
    else {
      enqueueResponse(&pendingReq, 0, 0, STATUS_ERROR);
    }
  }

  task void sendNextRespTask() {
    uint8_t slot;

    atomic {
      if (!radioReady || qSize == 0) {
        radioBusy = FALSE;
        return;
      }

      slot = qTail;
    }

    if (call AMSend.send(BASE_STATION_ADDR,
                         &respQueue[slot],
                         sizeof(my_packet_t)) != SUCCESS) {
      post sendNextRespTask();
    }
  }

  event void AMSend.sendDone(message_t* msg, error_t err) {
    if (err == SUCCESS) {
      atomic {
        if (qSize > 0 && msg == &respQueue[qTail]) {
          qTail = (qTail + 1) % RESP_QUEUE_LEN;
          qSize--;
        }
      }
    }

    post sendNextRespTask();
  }
}