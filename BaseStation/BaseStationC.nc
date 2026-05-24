#undef TOS_NODE_ID
#define TOS_NODE_ID 0  

#include "AM.h"
#include "my_packet.h"

module BaseStationC {
  uses interface Boot;
  uses interface Leds;

  uses interface SplitControl as RadioControl;
  uses interface Receive as RadioReceive;
  uses interface AMPacket as RadioAMPacket;

  uses interface SplitControl as SerialControl;
  uses interface AMSend as SerialSend;
  uses interface Packet as SerialPacket;
  uses interface AMPacket as SerialAMPacket;
}
implementation {

  enum {
    UART_QUEUE_LEN = 12
  };

  message_t uartQueue[UART_QUEUE_LEN];
  am_addr_t uartSrc[UART_QUEUE_LEN];

  uint8_t qHead = 0;
  uint8_t qTail = 0;
  uint8_t qSize = 0;

  bool serialReady = FALSE;
  bool serialBusy  = FALSE;

  task void sendNextTask();

  bool enqueuePacket(my_packet_t* pkt, am_addr_t src) {
    uint8_t slot = 0;
    bool ok = TRUE;
    bool kick = FALSE;
    my_packet_t* out;

    atomic {
      if (qSize >= UART_QUEUE_LEN) {
        ok = FALSE;
      }
      else {
        slot = qHead;
        qHead = (qHead + 1) % UART_QUEUE_LEN;
        qSize++;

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

    *out = *pkt;
    uartSrc[slot] = src;

    if (kick) {
      post sendNextTask();
    }

    return TRUE;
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
        if (qSize > 0 && !serialBusy) {
          serialBusy = TRUE;
          kick = TRUE;
        }
      }

      if (kick) {
        post sendNextTask();
      }
    }
    else {
      call SerialControl.start();
    }
  }

  event void RadioControl.startDone(error_t err) {
    if (err != SUCCESS) {
      call RadioControl.start();
    }
  }

  event void SerialControl.stopDone(error_t err) { }
  event void RadioControl.stopDone(error_t err) { }

  event message_t* RadioReceive.receive(message_t* msg, void* payload, uint8_t len) {
    am_addr_t src;

    if (len != sizeof(my_packet_t)) {
      return msg;
    }

    src = call RadioAMPacket.source(msg);

    if (enqueuePacket((my_packet_t*)payload, src)) {
      call Leds.led0Toggle();
    }
    else {
      call Leds.led2Toggle();
    }

    return msg;
  }

  task void sendNextTask() {
    uint8_t slot;

    atomic {
      if (!serialReady || qSize == 0) {
        serialBusy = FALSE;
        return;
      }
      slot = qTail;
    }

    call SerialAMPacket.setSource(&uartQueue[slot], uartSrc[slot]);

    if (call SerialSend.send(AM_BROADCAST_ADDR,
                             &uartQueue[slot],
                             sizeof(my_packet_t)) != SUCCESS) {
      post sendNextTask();
    }
  }

  event void SerialSend.sendDone(message_t* msg, error_t err) {
    if (err == SUCCESS) {
      atomic {
        if (qSize > 0 && msg == &uartQueue[qTail]) {
          qTail = (qTail + 1) % UART_QUEUE_LEN;
          qSize--;
        }
      }
      call Leds.led1Toggle();
    }
    else {
      call Leds.led2Toggle();
    }

    post sendNextTask();
  }
}
