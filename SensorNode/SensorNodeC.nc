#include "AM.h"
#include "UserButton.h"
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

  uses interface Notify<button_state_t> as Button;
  uses interface Timer<TMilli> as HelloTimer;
}
implementation {

  enum {
    RESP_QUEUE_LEN = 12,
    EVENT_STORE_SIZE = 5,
    BUTTON_EVENT_VALUE = 1,
    NUM_NODES = 4,
    HELLO_PERIOD_MS = 5000,
    HELLO_TIMEOUT_MS = 15000
  };

  typedef struct event_record {
    bool valid;
    uint16_t owner;
    uint16_t event_id;
    uint32_t global_time;
    uint16_t value;
  } event_record_t;

  message_t respQueue[RESP_QUEUE_LEN];
  am_addr_t respDest[RESP_QUEUE_LEN];

  uint8_t qHead = 0;
  uint8_t qTail = 0;
  uint8_t qSize = 0;

  bool radioReady = FALSE;
  bool radioBusy  = FALSE;
  bool sensorBusy = FALSE;

  uint8_t ledState = 0;

  my_packet_t pendingReq;

  event_record_t eventStore[EVENT_STORE_SIZE];
  uint8_t eventHead = 0;
  uint8_t eventCount = 0;
  uint16_t localEventSeq = 0;

  /*
   * Lightweight membership state.
   * To save memory, each node stores only one membership entry:
   * the closest alive node after itself in the logical ring.
   */
  uint16_t nextAliveNode = 0;
  uint32_t nextAliveLastSeen = 0;

  task void sendNextRespTask();

  am_addr_t myAddr() {
    return call AMPacket.address();   // command/radio routing
  }

  uint16_t myNodeId() {
    return TOS_NODE_ID;               // FTSP identity / event owner
  }

  uint32_t getLocalTimeNow() {
    return call GlobalTime.getLocalTime();
  }

  uint32_t getCurrentGlobalTime() {
    uint32_t t;
    error_t result;

    t = call GlobalTime.getLocalTime();
    result = call GlobalTime.local2Global(&t);

    if (result == SUCCESS) {
      return t;
    }

    return 0;
  }

  bool validNodeId(uint16_t nodeId) {
    return nodeId >= 1 && nodeId <= NUM_NODES;
  }

  uint8_t ringDistance(uint16_t from, uint16_t to) {
    if (!validNodeId(from) || !validNodeId(to) || from == to) {
      return 0;
    }

    if (to > from) {
      return to - from;
    }

    return NUM_NODES - from + to;
  }

  bool nextAliveIsValid() {
    uint32_t now;

    if (!validNodeId(nextAliveNode)) {
      return FALSE;
    }

    now = getLocalTimeNow();

    if (now - nextAliveLastSeen > HELLO_TIMEOUT_MS) {
      nextAliveNode = 0;
      nextAliveLastSeen = 0;
      return FALSE;
    }

    return TRUE;
  }

  void updateNextAlive(uint16_t candidate) {
    uint8_t candDist;
    uint8_t curDist;

    if (!validNodeId(candidate) || candidate == myNodeId()) {
      return;
    }

    /* Expire stale cached membership before comparing candidates. */
    nextAliveIsValid();

    candDist = ringDistance(myNodeId(), candidate);

    if (!validNodeId(nextAliveNode)) {
      nextAliveNode = candidate;
      nextAliveLastSeen = getLocalTimeNow();
      return;
    }

    curDist = ringDistance(myNodeId(), nextAliveNode);

    /* Keep only the closest alive successor in the logical ring. */
    if (candDist < curDist) {
      nextAliveNode = candidate;
    }

    if (candidate == nextAliveNode) {
      nextAliveLastSeen = getLocalTimeNow();
    }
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

  bool enqueuePacketTo(am_addr_t dest, my_packet_t* outPkt) {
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

    *out = *outPkt;
    respDest[slot] = dest;

    if (kick) {
      post sendNextRespTask();
    }

    return TRUE;
  }

  bool enqueueResponse(my_packet_t* req, uint16_t value, uint32_t timeValue, uint8_t status) {
    my_packet_t out;

    out.msg_type   = MSG_CMD_RESP;
    out.cmd        = req->cmd;
    out.seq_num    = req->seq_num;
    out.src        = myAddr();
    out.target     = req->target;
    out.value      = value;
    out.status     = status;
    out.time_value = timeValue;

    out.event_index = 0;
    out.event_count = 0;
    out.event_owner = 0;
    out.event_id = 0;
    out.event_value = 0;

    return enqueuePacketTo(BASE_STATION_ADDR, &out);
  }

  bool enqueueEventResponse(my_packet_t* req, uint8_t index, event_record_t* ev) {
    my_packet_t out;

    out.msg_type = MSG_CMD_RESP;
    out.cmd = CMD_GET_EVENTS;
    out.seq_num = req->seq_num;
    out.src = myAddr();
    out.target = req->target;
    out.value = ev->value;
    out.status = STATUS_OK;
    out.time_value = ev->global_time;

    out.event_index = index;
    out.event_count = eventCount;
    out.event_owner = ev->owner;
    out.event_id = ev->event_id;
    out.event_value = ev->value;

    return enqueuePacketTo(BASE_STATION_ADDR, &out);
  }

  bool enqueueEmptyEventsResponse(my_packet_t* req) {
    my_packet_t out;

    out.msg_type = MSG_CMD_RESP;
    out.cmd = CMD_GET_EVENTS;
    out.seq_num = req->seq_num;
    out.src = myAddr();
    out.target = req->target;
    out.value = 0;
    out.status = STATUS_EMPTY;
    out.time_value = 0;

    out.event_index = 0;
    out.event_count = 0;
    out.event_owner = 0;
    out.event_id = 0;
    out.event_value = 0;

    return enqueuePacketTo(BASE_STATION_ADDR, &out);
  }

  void sendHello() {
    my_packet_t out;

    out.msg_type = MSG_CMD_REQ;
    out.cmd = CMD_NODE_HELLO;
    out.seq_num = 0;
    out.src = myAddr();
    out.target = AM_BROADCAST_ADDR;
    out.value = myNodeId();
    out.status = 0;
    out.time_value = getCurrentGlobalTime();

    out.event_index = 0;
    out.event_count = 0;
    out.event_owner = 0;
    out.event_id = 0;
    out.event_value = 0;

    enqueuePacketTo(AM_BROADCAST_ADDR, &out);
  }

  void handleNodeHello(my_packet_t* pkt) {
    updateNextAlive(pkt->value);
  }

  void clearEvents() {
    uint8_t i;

    for (i = 0; i < EVENT_STORE_SIZE; i++) {
      eventStore[i].valid = FALSE;
      eventStore[i].owner = 0;
      eventStore[i].event_id = 0;
      eventStore[i].global_time = 0;
      eventStore[i].value = 0;
    }

    eventHead = 0;
    eventCount = 0;
  }

  void storeLocalButtonEvent() {
    uint8_t slot;

    localEventSeq++;

    slot = eventHead;

    eventStore[slot].valid = TRUE;
    eventStore[slot].owner = myNodeId();
    eventStore[slot].event_id = localEventSeq;
    eventStore[slot].global_time = getCurrentGlobalTime();
    eventStore[slot].value = BUTTON_EVENT_VALUE;

    eventHead = (eventHead + 1) % EVENT_STORE_SIZE;

    if (eventCount < EVENT_STORE_SIZE) {
      eventCount++;
    }

    /*
     * Button event stored: visual debug indicator.
     */
    call Leds.led0Toggle();
  }

  void sendStoredEvents(my_packet_t* req) {
    uint8_t i;
    uint8_t idx;
    uint8_t sent = 0;

    if (eventCount == 0) {
      enqueueEmptyEventsResponse(req);
      return;
    }

    /*
     * eventHead is the next write position.
     * If the buffer is full, eventHead is also the oldest record position.
     * If the buffer is not full, records are stored from index 0.
     */
    for (i = 0; i < EVENT_STORE_SIZE; i++) {
      if (eventCount == EVENT_STORE_SIZE) {
        idx = (eventHead + i) % EVENT_STORE_SIZE;
      }
      else {
        idx = i;
      }

      if (eventStore[idx].valid) {
        enqueueEventResponse(req, sent, &eventStore[idx]);
        sent++;
      }
    }
  }

  event void Boot.booted() {
    applyLed(myNodeId() & 0x07);

    call Button.enable();
    call AMControl.start();

    /*
     * Stagger periods slightly by node ID to reduce repeated collisions.
     */
    call HelloTimer.startPeriodic(HELLO_PERIOD_MS + (myNodeId() * 137));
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

  event void HelloTimer.fired() {
    if (radioReady) {
      sendHello();
    }
  }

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

    /*
     * HELLO is broadcast membership traffic and should be accepted by all nodes.
     */
    if (req->cmd != CMD_NODE_HELLO) {
      addr = myAddr();

      if (req->target != addr && req->target != AM_BROADCAST_ADDR) {
        return msg;
      }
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

      case CMD_GET_EVENTS:
        sendStoredEvents(req);
        break;

      case CMD_CLEAR_EVENTS:
        clearEvents();
        enqueueResponse(req, 0, 0, STATUS_OK);
        break;

      case CMD_NODE_HELLO:
        handleNodeHello(req);
        break;

      case CMD_GET_NEXT_ALIVE:
        nextAliveIsValid();
        enqueueResponse(req, nextAliveNode, 0, STATUS_OK);
        break;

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

  event void Button.notify(button_state_t state) {
    if (state == BUTTON_PRESSED) {
      storeLocalButtonEvent();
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

    if (call AMSend.send(respDest[slot],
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
