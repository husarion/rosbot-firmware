#pragma once
// MESSAGE ROSBOT_FIRMWARE_ID PACKING

#define MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID 11022


typedef struct __mavlink_rosbot_firmware_id_t {
 uint8_t sha256[32]; /*<  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.*/
 uint8_t power_board_sha256[32]; /*<  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).*/
 uint8_t session[16]; /*<  Opaque id of this link session.*/
} mavlink_rosbot_firmware_id_t;

#define MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN 80
#define MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN 80
#define MAVLINK_MSG_ID_11022_LEN 80
#define MAVLINK_MSG_ID_11022_MIN_LEN 80

#define MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC 204
#define MAVLINK_MSG_ID_11022_CRC 204

#define MAVLINK_MSG_ROSBOT_FIRMWARE_ID_FIELD_SHA256_LEN 32
#define MAVLINK_MSG_ROSBOT_FIRMWARE_ID_FIELD_POWER_BOARD_SHA256_LEN 32
#define MAVLINK_MSG_ROSBOT_FIRMWARE_ID_FIELD_SESSION_LEN 16

#if MAVLINK_COMMAND_24BIT
#define MAVLINK_MESSAGE_INFO_ROSBOT_FIRMWARE_ID { \
    11022, \
    "ROSBOT_FIRMWARE_ID", \
    3, \
    {  { "sha256", NULL, MAVLINK_TYPE_UINT8_T, 32, 0, offsetof(mavlink_rosbot_firmware_id_t, sha256) }, \
         { "power_board_sha256", NULL, MAVLINK_TYPE_UINT8_T, 32, 32, offsetof(mavlink_rosbot_firmware_id_t, power_board_sha256) }, \
         { "session", NULL, MAVLINK_TYPE_UINT8_T, 16, 64, offsetof(mavlink_rosbot_firmware_id_t, session) }, \
         } \
}
#else
#define MAVLINK_MESSAGE_INFO_ROSBOT_FIRMWARE_ID { \
    "ROSBOT_FIRMWARE_ID", \
    3, \
    {  { "sha256", NULL, MAVLINK_TYPE_UINT8_T, 32, 0, offsetof(mavlink_rosbot_firmware_id_t, sha256) }, \
         { "power_board_sha256", NULL, MAVLINK_TYPE_UINT8_T, 32, 32, offsetof(mavlink_rosbot_firmware_id_t, power_board_sha256) }, \
         { "session", NULL, MAVLINK_TYPE_UINT8_T, 16, 64, offsetof(mavlink_rosbot_firmware_id_t, session) }, \
         } \
}
#endif

/**
 * @brief Pack a rosbot_firmware_id message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 *
 * @param sha256  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.
 * @param power_board_sha256  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).
 * @param session  Opaque id of this link session.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_pack(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg,
                               const uint8_t *sha256, const uint8_t *power_board_sha256, const uint8_t *session)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN];

    _mav_put_uint8_t_array(buf, 0, sha256, 32);
    _mav_put_uint8_t_array(buf, 32, power_board_sha256, 32);
    _mav_put_uint8_t_array(buf, 64, session, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#else
    mavlink_rosbot_firmware_id_t packet;

    mav_array_assign_uint8_t(packet.sha256, sha256, 32);
    mav_array_assign_uint8_t(packet.power_board_sha256, power_board_sha256, 32);
    mav_array_assign_uint8_t(packet.session, session, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID;
    return mavlink_finalize_message(msg, system_id, component_id, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
}

/**
 * @brief Pack a rosbot_firmware_id message
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 *
 * @param sha256  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.
 * @param power_board_sha256  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).
 * @param session  Opaque id of this link session.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_pack_status(uint8_t system_id, uint8_t component_id, mavlink_status_t *_status, mavlink_message_t* msg,
                               const uint8_t *sha256, const uint8_t *power_board_sha256, const uint8_t *session)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN];

    _mav_put_uint8_t_array(buf, 0, sha256, 32);
    _mav_put_uint8_t_array(buf, 32, power_board_sha256, 32);
    _mav_put_uint8_t_array(buf, 64, session, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#else
    mavlink_rosbot_firmware_id_t packet;

    mav_array_memcpy(packet.sha256, sha256, sizeof(uint8_t)*32);
    mav_array_memcpy(packet.power_board_sha256, power_board_sha256, sizeof(uint8_t)*32);
    mav_array_memcpy(packet.session, session, sizeof(uint8_t)*16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID;
#if MAVLINK_CRC_EXTRA
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#else
    return mavlink_finalize_message_buffer(msg, system_id, component_id, _status, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#endif
}

/**
 * @brief Pack a rosbot_firmware_id message on a channel
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param sha256  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.
 * @param power_board_sha256  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).
 * @param session  Opaque id of this link session.
 * @return length of the message in bytes (excluding serial stream start sign)
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_pack_chan(uint8_t system_id, uint8_t component_id, uint8_t chan,
                               mavlink_message_t* msg,
                                   const uint8_t *sha256,const uint8_t *power_board_sha256,const uint8_t *session)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN];

    _mav_put_uint8_t_array(buf, 0, sha256, 32);
    _mav_put_uint8_t_array(buf, 32, power_board_sha256, 32);
    _mav_put_uint8_t_array(buf, 64, session, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), buf, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#else
    mavlink_rosbot_firmware_id_t packet;

    mav_array_assign_uint8_t(packet.sha256, sha256, 32);
    mav_array_assign_uint8_t(packet.power_board_sha256, power_board_sha256, 32);
    mav_array_assign_uint8_t(packet.session, session, 16);
        memcpy(_MAV_PAYLOAD_NON_CONST(msg), &packet, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
#endif

    msg->msgid = MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID;
    return mavlink_finalize_message_chan(msg, system_id, component_id, chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
}

/**
 * @brief Encode a rosbot_firmware_id struct
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param msg The MAVLink message to compress the data into
 * @param rosbot_firmware_id C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_encode(uint8_t system_id, uint8_t component_id, mavlink_message_t* msg, const mavlink_rosbot_firmware_id_t* rosbot_firmware_id)
{
    return mavlink_msg_rosbot_firmware_id_pack(system_id, component_id, msg, rosbot_firmware_id->sha256, rosbot_firmware_id->power_board_sha256, rosbot_firmware_id->session);
}

/**
 * @brief Encode a rosbot_firmware_id struct on a channel
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param chan The MAVLink channel this message will be sent over
 * @param msg The MAVLink message to compress the data into
 * @param rosbot_firmware_id C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_encode_chan(uint8_t system_id, uint8_t component_id, uint8_t chan, mavlink_message_t* msg, const mavlink_rosbot_firmware_id_t* rosbot_firmware_id)
{
    return mavlink_msg_rosbot_firmware_id_pack_chan(system_id, component_id, chan, msg, rosbot_firmware_id->sha256, rosbot_firmware_id->power_board_sha256, rosbot_firmware_id->session);
}

/**
 * @brief Encode a rosbot_firmware_id struct with provided status structure
 *
 * @param system_id ID of this system
 * @param component_id ID of this component (e.g. 200 for IMU)
 * @param status MAVLink status structure
 * @param msg The MAVLink message to compress the data into
 * @param rosbot_firmware_id C-struct to read the message contents from
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_encode_status(uint8_t system_id, uint8_t component_id, mavlink_status_t* _status, mavlink_message_t* msg, const mavlink_rosbot_firmware_id_t* rosbot_firmware_id)
{
    return mavlink_msg_rosbot_firmware_id_pack_status(system_id, component_id, _status, msg,  rosbot_firmware_id->sha256, rosbot_firmware_id->power_board_sha256, rosbot_firmware_id->session);
}

/**
 * @brief Send a rosbot_firmware_id message
 * @param chan MAVLink channel to send the message
 *
 * @param sha256  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.
 * @param power_board_sha256  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).
 * @param session  Opaque id of this link session.
 */
#ifdef MAVLINK_USE_CONVENIENCE_FUNCTIONS

static inline void mavlink_msg_rosbot_firmware_id_send(mavlink_channel_t chan, const uint8_t *sha256, const uint8_t *power_board_sha256, const uint8_t *session)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char buf[MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN];

    _mav_put_uint8_t_array(buf, 0, sha256, 32);
    _mav_put_uint8_t_array(buf, 32, power_board_sha256, 32);
    _mav_put_uint8_t_array(buf, 64, session, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID, buf, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#else
    mavlink_rosbot_firmware_id_t packet;

    mav_array_assign_uint8_t(packet.sha256, sha256, 32);
    mav_array_assign_uint8_t(packet.power_board_sha256, power_board_sha256, 32);
    mav_array_assign_uint8_t(packet.session, session, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID, (const char *)&packet, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#endif
}

/**
 * @brief Send a rosbot_firmware_id message
 * @param chan MAVLink channel to send the message
 * @param struct The MAVLink struct to serialize
 */
static inline void mavlink_msg_rosbot_firmware_id_send_struct(mavlink_channel_t chan, const mavlink_rosbot_firmware_id_t* rosbot_firmware_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_rosbot_firmware_id_send(chan, rosbot_firmware_id->sha256, rosbot_firmware_id->power_board_sha256, rosbot_firmware_id->session);
#else
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID, (const char *)rosbot_firmware_id, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#endif
}

#if MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN <= MAVLINK_MAX_PAYLOAD_LEN
/*
  This variant of _send() can be used to save stack space by reusing
  memory from the receive buffer.  The caller provides a
  mavlink_message_t which is the size of a full mavlink message. This
  is usually the receive buffer for the channel, and allows a reply to an
  incoming message with minimum stack space usage.
 */
static inline void mavlink_msg_rosbot_firmware_id_send_buf(mavlink_message_t *msgbuf, mavlink_channel_t chan,  const uint8_t *sha256, const uint8_t *power_board_sha256, const uint8_t *session)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    char *buf = (char *)msgbuf;

    _mav_put_uint8_t_array(buf, 0, sha256, 32);
    _mav_put_uint8_t_array(buf, 32, power_board_sha256, 32);
    _mav_put_uint8_t_array(buf, 64, session, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID, buf, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#else
    mavlink_rosbot_firmware_id_t *packet = (mavlink_rosbot_firmware_id_t *)msgbuf;

    mav_array_assign_uint8_t(packet->sha256, sha256, 32);
    mav_array_assign_uint8_t(packet->power_board_sha256, power_board_sha256, 32);
    mav_array_assign_uint8_t(packet->session, session, 16);
    _mav_finalize_message_chan_send(chan, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID, (const char *)packet, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_CRC);
#endif
}
#endif

#endif

// MESSAGE ROSBOT_FIRMWARE_ID UNPACKING


/**
 * @brief Get field sha256 from rosbot_firmware_id message
 *
 * @return  SHA-256 of the running MCU image, equal to sha256sum of the .bin that was flashed.
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_get_sha256(const mavlink_message_t* msg, uint8_t *sha256)
{
    return _MAV_RETURN_uint8_t_array(msg, sha256, 32,  0);
}

/**
 * @brief Get field power_board_sha256 from rosbot_firmware_id message
 *
 * @return  SHA-256 of the ROSbot XL power board image, all zeros until it reports one (power board firmware v1.2.0+).
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_get_power_board_sha256(const mavlink_message_t* msg, uint8_t *power_board_sha256)
{
    return _MAV_RETURN_uint8_t_array(msg, power_board_sha256, 32,  32);
}

/**
 * @brief Get field session from rosbot_firmware_id message
 *
 * @return  Opaque id of this link session.
 */
static inline uint16_t mavlink_msg_rosbot_firmware_id_get_session(const mavlink_message_t* msg, uint8_t *session)
{
    return _MAV_RETURN_uint8_t_array(msg, session, 16,  64);
}

/**
 * @brief Decode a rosbot_firmware_id message into a struct
 *
 * @param msg The message to decode
 * @param rosbot_firmware_id C-struct to decode the message contents into
 */
static inline void mavlink_msg_rosbot_firmware_id_decode(const mavlink_message_t* msg, mavlink_rosbot_firmware_id_t* rosbot_firmware_id)
{
#if MAVLINK_NEED_BYTE_SWAP || !MAVLINK_ALIGNED_FIELDS
    mavlink_msg_rosbot_firmware_id_get_sha256(msg, rosbot_firmware_id->sha256);
    mavlink_msg_rosbot_firmware_id_get_power_board_sha256(msg, rosbot_firmware_id->power_board_sha256);
    mavlink_msg_rosbot_firmware_id_get_session(msg, rosbot_firmware_id->session);
#else
        uint8_t len = msg->len < MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN? msg->len : MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN;
        memset(rosbot_firmware_id, 0, MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_LEN);
    memcpy(rosbot_firmware_id, _MAV_PAYLOAD(msg), len);
#endif
}
