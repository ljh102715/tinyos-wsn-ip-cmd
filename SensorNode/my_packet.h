#ifndef MY_PACKET_H
#define MY_PACKET_H

enum {
  AM_MY_PACKET       = 0x93,
  SAMPLE_PERIOD_MS  = 1024,
  BASE_STATION_ADDR = 0,
};

typedef nx_struct my_packet {
  nx_uint16_t node_id;
  nx_uint16_t seq_num;

  nx_uint32_t local_timestamp;
  nx_uint32_t global_timestamp;

  nx_uint16_t temperature;
  nx_uint16_t battery_level;

  nx_uint8_t  ftsp_valid;
  nx_uint16_t ftsp_root_id;
} my_packet_t;

#endif