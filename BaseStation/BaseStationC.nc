#include "AM.h"
#include "my_packet.h"

module BaseStationC {
  uses interface Boot;
  uses interface Leds;

  uses interface SplitControl as RadioControl;
  uses interface Receive as RadioReceive;
  uses interface AMSend as RadioSend;
  uses interface Packet as RadioPacket;
  uses interface AMPacket as RadioAMPacket;

  uses interface SplitControl as SerialControl;
  uses interface Receive as SerialReceive;
  uses interface AMSend as SerialSend;
  uses interface Packet as SerialPacket;
  uses interface AMPacket as SerialAMPacket;
}
implementation {

  enum {
    UART_QUEUE_LEN  = 12,
    RADIO_QUEUE_LEN = 12
  };

  /*
   * SensorNode -> BaseStation -> Windows
   */
  message_t uartQueue[UART_QUEUE_LEN];
  am_addr_t uartSrc[UART_QUEUE_LEN];

  uint8_t uartHead = 0;
  uint8_t uartTail = 0;
  uint8_t uartSize = 0;

  /*
   * Windows -> BaseStation -> SensorNode
   */
  message_t radioQueue[RADIO_QUEUE_LEN];
  am_addr_t radioDest[RADIO_QUEUE_LEN];

  uint8_t radioHead = 0;
  uint8_t radioTail = 0;
  uint8_t radioSize = 0;

  bool serialReady = FALSE;
  bool serialBusy  = FALSE;

  bool radioReady = FALSE;
  bool radioBusy  = FALSE;

  task void sendSerialNextTask();
  task void sendRadioNextTask();

  /*
   * SensorNode 응답을 Windows로 보내기 위한 Serial queue.
   */
  bool enqueueSerialPacket(my_packet_t* pkt, am_addr_t src) {
    uint8_t slot = 0;
    bool ok = TRUE;
    bool kick = FALSE;
    my_packet_t* out;

    atomic {
      if (uartSize >= UART_QUEUE_LEN) {
        ok = FALSE;
      }
      else {
        slot = uartHead;
        uartHead = (uartHead + 1) % UART_QUEUE_LEN;
        uartSize++;

        if (serialReady && !serialBusy) {
          serialBusy = TRUE;
          kick = TRUE;
        }
      }
    }

    if (!ok) {
      return FALSE;
    }

    call SerialPacket.clear(&uartQueue[slot]);

    out = (my_packet_t*)call SerialPacket.getPayload(&uartQueue[slot],
                                                     sizeof(my_packet_t));
    if (out == NULL) {
      return FALSE;
    }

    *out = *pkt;
    uartSrc[slot] = src;

    if (kick) {
      post sendSerialNextTask();
    }

    return TRUE;
  }

  /*
   * Windows 명령을 SensorNode로 보내기 위한 Radio queue.
   */
  bool enqueueRadioPacket(my_packet_t* pkt, am_addr_t dest) {
    uint8_t slot = 0;
    bool ok = TRUE;
    bool kick = FALSE;
    my_packet_t* out;

    atomic {
      if (radioSize >= RADIO_QUEUE_LEN) {
        ok = FALSE;
      }
      else {
        slot = radioHead;
        radioHead = (radioHead + 1) % RADIO_QUEUE_LEN;
        radioSize++;

        if (radioReady && !radioBusy) {
          radioBusy = TRUE;
          kick = TRUE;
        }
      }
    }

    if (!ok) {
      return FALSE;
    }

    call RadioPacket.clear(&radioQueue[slot]);

    out = (my_packet_t*)call RadioPacket.getPayload(&radioQueue[slot],
                                                    sizeof(my_packet_t));
    if (out == NULL) {
      return FALSE;
    }

    *out = *pkt;
    radioDest[slot] = dest;

    if (kick) {
      post sendRadioNextTask();
    }

    return TRUE;
  }

  void makeBusyResponse(my_packet_t* req, my_packet_t* resp) {
    resp->msg_type = MSG_CMD_RESP;
    resp->cmd      = req->cmd;
    resp->seq_num  = req->seq_num;
    resp->src      = BASE_STATION_ADDR;
    resp->target   = req->target;
    resp->value    = 0;
    resp->status   = STATUS_BUSY;
  }

  event void Boot.booted() {
    call SerialControl.start();
    call RadioControl.start();
  }

  event void SerialControl.startDone(error_t err) {
    bool kick = FALSE;

    if (err == SUCCESS) {
      atomic {
        serialReady = TRUE;

        if (uartSize > 0 && !serialBusy) {
          serialBusy = TRUE;
          kick = TRUE;
        }
      }

      if (kick) {
        post sendSerialNextTask();
      }
    }
    else {
      call SerialControl.start();
    }
  }

  event void RadioControl.startDone(error_t err) {
    bool kick = FALSE;

    if (err == SUCCESS) {
      atomic {
        radioReady = TRUE;

        if (radioSize > 0 && !radioBusy) {
          radioBusy = TRUE;
          kick = TRUE;
        }
      }

      if (kick) {
        post sendRadioNextTask();
      }
    }
    else {
      call RadioControl.start();
    }
  }

  event void SerialControl.stopDone(error_t err) { }
  event void RadioControl.stopDone(error_t err) { }

  /*
   * SensorNode -> BaseStation
   * SensorNode 응답을 Windows로.
   *
   */
  event message_t* RadioReceive.receive(message_t* msg, void* payload, uint8_t len) {
    am_addr_t src;
    my_packet_t* pkt;

    if (len != sizeof(my_packet_t)) {
      return msg;
    }

    pkt = (my_packet_t*)payload;

    /*
     * SensorNode 응답만 Windows로.
     */
    if (pkt->msg_type != MSG_CMD_RESP) {
      return msg;
    }

    src = call RadioAMPacket.source(msg);

    if (enqueueSerialPacket(pkt, src)) {
      call Leds.led0Toggle();
    }
    else {
      call Leds.led2Toggle();
    }

    return msg;
  }

  /*
   * Windows -> BaseStation
   * Windows에서 받은 명령을 target SensorNode로 radio 전송.
   */
  event message_t* SerialReceive.receive(message_t* msg, void* payload, uint8_t len) {
    my_packet_t* pkt;
    my_packet_t busyResp;


    if (len != sizeof(my_packet_t)) {
      return msg;
    }

    pkt = (my_packet_t*)payload;

    if (pkt->msg_type != MSG_CMD_REQ) {
      return msg;
    }

    pkt->src = BASE_STATION_ADDR;

    if (enqueueRadioPacket(pkt, pkt->target)) {
      call Leds.led0Toggle();
    }
    else {
      makeBusyResponse(pkt, &busyResp);
      enqueueSerialPacket(&busyResp, BASE_STATION_ADDR);
      call Leds.led2Toggle();
    }

    return msg;
  }

  /*
   * BaseStation -> Windows serial send
   */
  task void sendSerialNextTask() {
    uint8_t slot;

    atomic {
      if (!serialReady || uartSize == 0) {
        serialBusy = FALSE;
        return;
      }

      slot = uartTail;
    }

    call SerialAMPacket.setSource(&uartQueue[slot], uartSrc[slot]);

    if (call SerialSend.send(AM_BROADCAST_ADDR,
                             &uartQueue[slot],
                             sizeof(my_packet_t)) != SUCCESS) {
      post sendSerialNextTask();
    }
  }

  event void SerialSend.sendDone(message_t* msg, error_t err) {
    if (err == SUCCESS) {
      atomic {
        if (uartSize > 0 && msg == &uartQueue[uartTail]) {
          uartTail = (uartTail + 1) % UART_QUEUE_LEN;
          uartSize--;
        }
      }

      call Leds.led1Toggle();
    }
    else {
      call Leds.led2Toggle();
    }

    post sendSerialNextTask();
  }

  /*
   * BaseStation -> SensorNode radio send
   */
  task void sendRadioNextTask() {
    uint8_t slot;
    am_addr_t dest;

    atomic {
      if (!radioReady || radioSize == 0) {
        radioBusy = FALSE;
        return;
      }

      slot = radioTail;
      dest = radioDest[slot];
    }

    if (call RadioSend.send(dest,
                            &radioQueue[slot],
                            sizeof(my_packet_t)) != SUCCESS) {
      post sendRadioNextTask();
    }
  }

  event void RadioSend.sendDone(message_t* msg, error_t err) {
    if (err == SUCCESS) {
      atomic {
        if (radioSize > 0 && msg == &radioQueue[radioTail]) {
          radioTail = (radioTail + 1) % RADIO_QUEUE_LEN;
          radioSize--;
        }
      }

      call Leds.led1Toggle();
    }
    else {
      call Leds.led2Toggle();
    }

    post sendRadioNextTask();
  }
}