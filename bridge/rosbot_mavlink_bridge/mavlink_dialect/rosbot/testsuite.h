/** @file
 *    @brief MAVLink comm protocol testsuite generated from rosbot.xml
 *    @see https://mavlink.io/en/
 */
#pragma once
#ifndef ROSBOT_TESTSUITE_H
#define ROSBOT_TESTSUITE_H

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MAVLINK_TEST_ALL
#define MAVLINK_TEST_ALL
static void mavlink_test_common(uint8_t, uint8_t, mavlink_message_t *last_msg);
static void mavlink_test_rosbot(uint8_t, uint8_t, mavlink_message_t *last_msg);

static void mavlink_test_all(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
    mavlink_test_common(system_id, component_id, last_msg);
    mavlink_test_rosbot(system_id, component_id, last_msg);
}
#endif

#include "../common/testsuite.h"


static void mavlink_test_rosbot_imu(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_IMU >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_imu_t packet_in = {
        93372036854775807ULL,{ 73.0, 74.0, 75.0, 76.0 },{ 185.0, 186.0, 187.0 },{ 269.0, 270.0, 271.0 }
    };
    mavlink_rosbot_imu_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.time_boot_us = packet_in.time_boot_us;
        
        mav_array_memcpy(packet1.quaternion, packet_in.quaternion, sizeof(float)*4);
        mav_array_memcpy(packet1.angular_velocity, packet_in.angular_velocity, sizeof(float)*3);
        mav_array_memcpy(packet1.linear_acceleration, packet_in.linear_acceleration, sizeof(float)*3);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_IMU_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_IMU_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_imu_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_pack(system_id, component_id, &msg , packet1.time_boot_us , packet1.quaternion , packet1.angular_velocity , packet1.linear_acceleration );
    mavlink_msg_rosbot_imu_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.time_boot_us , packet1.quaternion , packet1.angular_velocity , packet1.linear_acceleration );
    mavlink_msg_rosbot_imu_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_imu_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_send(MAVLINK_COMM_1 , packet1.time_boot_us , packet1.quaternion , packet1.angular_velocity , packet1.linear_acceleration );
    mavlink_msg_rosbot_imu_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_IMU") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_IMU) != NULL);
#endif
}

static void mavlink_test_rosbot_joint_state(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_JOINT_STATE >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_joint_state_t packet_in = {
        93372036854775807ULL,{ 73.0, 74.0, 75.0, 76.0 },{ 185.0, 186.0, 187.0, 188.0 },{ 297.0, 298.0, 299.0, 300.0 }
    };
    mavlink_rosbot_joint_state_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.time_boot_us = packet_in.time_boot_us;
        
        mav_array_memcpy(packet1.position, packet_in.position, sizeof(float)*4);
        mav_array_memcpy(packet1.velocity, packet_in.velocity, sizeof(float)*4);
        mav_array_memcpy(packet1.effort, packet_in.effort, sizeof(float)*4);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_JOINT_STATE_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_JOINT_STATE_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_joint_state_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_joint_state_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_joint_state_pack(system_id, component_id, &msg , packet1.time_boot_us , packet1.position , packet1.velocity , packet1.effort );
    mavlink_msg_rosbot_joint_state_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_joint_state_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.time_boot_us , packet1.position , packet1.velocity , packet1.effort );
    mavlink_msg_rosbot_joint_state_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_joint_state_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_joint_state_send(MAVLINK_COMM_1 , packet1.time_boot_us , packet1.position , packet1.velocity , packet1.effort );
    mavlink_msg_rosbot_joint_state_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_JOINT_STATE") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_JOINT_STATE) != NULL);
#endif
}

static void mavlink_test_rosbot_buttons(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_BUTTONS >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_buttons_t packet_in = {
        93372036854775807ULL,29
    };
    mavlink_rosbot_buttons_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.time_boot_us = packet_in.time_boot_us;
        packet1.mask = packet_in.mask;
        
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_BUTTONS_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_BUTTONS_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_buttons_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_buttons_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_buttons_pack(system_id, component_id, &msg , packet1.time_boot_us , packet1.mask );
    mavlink_msg_rosbot_buttons_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_buttons_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.time_boot_us , packet1.mask );
    mavlink_msg_rosbot_buttons_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_buttons_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_buttons_send(MAVLINK_COMM_1 , packet1.time_boot_us , packet1.mask );
    mavlink_msg_rosbot_buttons_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_BUTTONS") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_BUTTONS) != NULL);
#endif
}

static void mavlink_test_rosbot_imu_calibration(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_IMU_CALIBRATION >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_imu_calibration_t packet_in = {
        5,72,139,206,17,84,151,218
    };
    mavlink_rosbot_imu_calibration_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.sys = packet_in.sys;
        packet1.gyro = packet_in.gyro;
        packet1.accel = packet_in.accel;
        packet1.mag = packet_in.mag;
        packet1.state = packet_in.state;
        packet1.save_seq = packet_in.save_seq;
        packet1.has_saved = packet_in.has_saved;
        packet1.session = packet_in.session;
        
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_IMU_CALIBRATION_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_IMU_CALIBRATION_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_calibration_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_imu_calibration_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_calibration_pack(system_id, component_id, &msg , packet1.sys , packet1.gyro , packet1.accel , packet1.mag , packet1.state , packet1.save_seq , packet1.has_saved , packet1.session );
    mavlink_msg_rosbot_imu_calibration_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_calibration_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.sys , packet1.gyro , packet1.accel , packet1.mag , packet1.state , packet1.save_seq , packet1.has_saved , packet1.session );
    mavlink_msg_rosbot_imu_calibration_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_imu_calibration_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_imu_calibration_send(MAVLINK_COMM_1 , packet1.sys , packet1.gyro , packet1.accel , packet1.mag , packet1.state , packet1.save_seq , packet1.has_saved , packet1.session );
    mavlink_msg_rosbot_imu_calibration_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_IMU_CALIBRATION") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_IMU_CALIBRATION) != NULL);
#endif
}

static void mavlink_test_rosbot_power_supply(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_POWER_SUPPLY >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_power_supply_t packet_in = {
        17235,139,206,17,17495
    };
    mavlink_rosbot_power_supply_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.design_capacity_mah = packet_in.design_capacity_mah;
        packet1.status = packet_in.status;
        packet1.charger_type = packet_in.charger_type;
        packet1.present = packet_in.present;
        packet1.capacity_mah = packet_in.capacity_mah;
        
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_POWER_SUPPLY_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_POWER_SUPPLY_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_supply_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_power_supply_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_supply_pack(system_id, component_id, &msg , packet1.status , packet1.charger_type , packet1.present , packet1.design_capacity_mah , packet1.capacity_mah );
    mavlink_msg_rosbot_power_supply_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_supply_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.status , packet1.charger_type , packet1.present , packet1.design_capacity_mah , packet1.capacity_mah );
    mavlink_msg_rosbot_power_supply_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_power_supply_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_supply_send(MAVLINK_COMM_1 , packet1.status , packet1.charger_type , packet1.present , packet1.design_capacity_mah , packet1.capacity_mah );
    mavlink_msg_rosbot_power_supply_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_POWER_SUPPLY") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_POWER_SUPPLY) != NULL);
#endif
}

static void mavlink_test_rosbot_wheel_setpoints(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_WHEEL_SETPOINTS >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_wheel_setpoints_t packet_in = {
        93372036854775807ULL,{ 73.0, 74.0, 75.0, 76.0 }
    };
    mavlink_rosbot_wheel_setpoints_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.time_boot_us = packet_in.time_boot_us;
        
        mav_array_memcpy(packet1.velocity, packet_in.velocity, sizeof(float)*4);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_WHEEL_SETPOINTS_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_WHEEL_SETPOINTS_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_wheel_setpoints_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_wheel_setpoints_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_wheel_setpoints_pack(system_id, component_id, &msg , packet1.time_boot_us , packet1.velocity );
    mavlink_msg_rosbot_wheel_setpoints_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_wheel_setpoints_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.time_boot_us , packet1.velocity );
    mavlink_msg_rosbot_wheel_setpoints_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_wheel_setpoints_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_wheel_setpoints_send(MAVLINK_COMM_1 , packet1.time_boot_us , packet1.velocity );
    mavlink_msg_rosbot_wheel_setpoints_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_WHEEL_SETPOINTS") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_WHEEL_SETPOINTS) != NULL);
#endif
}

static void mavlink_test_rosbot_panel_leds(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_PANEL_LEDS >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_panel_leds_t packet_in = {
        5
    };
    mavlink_rosbot_panel_leds_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.mask = packet_in.mask;
        
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_PANEL_LEDS_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_PANEL_LEDS_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_panel_leds_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_panel_leds_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_panel_leds_pack(system_id, component_id, &msg , packet1.mask );
    mavlink_msg_rosbot_panel_leds_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_panel_leds_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.mask );
    mavlink_msg_rosbot_panel_leds_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_panel_leds_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_panel_leds_send(MAVLINK_COMM_1 , packet1.mask );
    mavlink_msg_rosbot_panel_leds_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_PANEL_LEDS") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_PANEL_LEDS) != NULL);
#endif
}

static void mavlink_test_rosbot_led_strip(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_LED_STRIP >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_led_strip_t packet_in = {
        5,{ 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 117, 118, 119, 120, 121, 122, 123, 124, 125 }
    };
    mavlink_rosbot_led_strip_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.count = packet_in.count;
        
        mav_array_memcpy(packet1.rgb, packet_in.rgb, sizeof(uint8_t)*54);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_LED_STRIP_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_LED_STRIP_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_led_strip_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_led_strip_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_led_strip_pack(system_id, component_id, &msg , packet1.count , packet1.rgb );
    mavlink_msg_rosbot_led_strip_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_led_strip_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.count , packet1.rgb );
    mavlink_msg_rosbot_led_strip_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_led_strip_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_led_strip_send(MAVLINK_COMM_1 , packet1.count , packet1.rgb );
    mavlink_msg_rosbot_led_strip_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_LED_STRIP") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_LED_STRIP) != NULL);
#endif
}

static void mavlink_test_rosbot_mcu_id(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_MCU_ID >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_mcu_id_t packet_in = {
        "ABCDEFGHIJKLMNOPQRSTUVW"
    };
    mavlink_rosbot_mcu_id_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        
        mav_array_memcpy(packet1.uid, packet_in.uid, sizeof(char)*24);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_MCU_ID_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_MCU_ID_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_mcu_id_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_mcu_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_mcu_id_pack(system_id, component_id, &msg , packet1.uid );
    mavlink_msg_rosbot_mcu_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_mcu_id_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.uid );
    mavlink_msg_rosbot_mcu_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_mcu_id_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_mcu_id_send(MAVLINK_COMM_1 , packet1.uid );
    mavlink_msg_rosbot_mcu_id_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_MCU_ID") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_MCU_ID) != NULL);
#endif
}

static void mavlink_test_rosbot_power_board(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_POWER_BOARD >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_power_board_t packet_in = {
        5,"BCDEFGHIJKL","NOPQRSTUVWX"
    };
    mavlink_rosbot_power_board_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.valid = packet_in.valid;
        
        mav_array_memcpy(packet1.firmware_version, packet_in.firmware_version, sizeof(char)*12);
        mav_array_memcpy(packet1.board_version, packet_in.board_version, sizeof(char)*12);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_POWER_BOARD_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_POWER_BOARD_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_board_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_power_board_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_board_pack(system_id, component_id, &msg , packet1.valid , packet1.firmware_version , packet1.board_version );
    mavlink_msg_rosbot_power_board_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_board_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.valid , packet1.firmware_version , packet1.board_version );
    mavlink_msg_rosbot_power_board_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_power_board_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_power_board_send(MAVLINK_COMM_1 , packet1.valid , packet1.firmware_version , packet1.board_version );
    mavlink_msg_rosbot_power_board_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_POWER_BOARD") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_POWER_BOARD) != NULL);
#endif
}

static void mavlink_test_rosbot_firmware_id(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_firmware_id_t packet_in = {
        { 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36 },{ 101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 117, 118, 119, 120, 121, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132 },{ 197, 198, 199, 200, 201, 202, 203, 204, 205, 206, 207, 208, 209, 210, 211, 212 }
    };
    mavlink_rosbot_firmware_id_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        
        mav_array_memcpy(packet1.sha256, packet_in.sha256, sizeof(uint8_t)*32);
        mav_array_memcpy(packet1.power_board_sha256, packet_in.power_board_sha256, sizeof(uint8_t)*32);
        mav_array_memcpy(packet1.session, packet_in.session, sizeof(uint8_t)*16);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_firmware_id_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_firmware_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_firmware_id_pack(system_id, component_id, &msg , packet1.sha256 , packet1.power_board_sha256 , packet1.session );
    mavlink_msg_rosbot_firmware_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_firmware_id_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.sha256 , packet1.power_board_sha256 , packet1.session );
    mavlink_msg_rosbot_firmware_id_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_firmware_id_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_firmware_id_send(MAVLINK_COMM_1 , packet1.sha256 , packet1.power_board_sha256 , packet1.session );
    mavlink_msg_rosbot_firmware_id_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_FIRMWARE_ID") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_FIRMWARE_ID) != NULL);
#endif
}

static void mavlink_test_rosbot_diagnostics(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
    mavlink_status_t *status = mavlink_get_channel_status(MAVLINK_COMM_0);
        if ((status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) && MAVLINK_MSG_ID_ROSBOT_DIAGNOSTICS >= 256) {
            return;
        }
#endif
    mavlink_message_t msg;
        uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
        uint16_t i;
    mavlink_rosbot_diagnostics_t packet_in = {
        963497464,963497672,963497880,963498088,963498296,963498504,963498712,18691,18795,18899,{ 19003, 19004, 19005, 19006 },{ 19419, 19420 },19627,19731,"YZABCDEFGHIJKLM",75,142,209,"RSTUVWXYZABCDEF",68,135
    };
    mavlink_rosbot_diagnostics_t packet1, packet2;
        memset(&packet1, 0, sizeof(packet1));
        packet1.uptime_ms = packet_in.uptime_ms;
        packet1.heap_free = packet_in.heap_free;
        packet1.heap_min_free = packet_in.heap_min_free;
        packet1.imu_errors = packet_in.imu_errors;
        packet1.link_tx_dropped = packet_in.link_tx_dropped;
        packet1.link_rx_errors = packet_in.link_rx_errors;
        packet1.fault_pc = packet_in.fault_pc;
        packet1.reset_cause = packet_in.reset_cause;
        packet1.cpu_idle = packet_in.cpu_idle;
        packet1.stack_min_free = packet_in.stack_min_free;
        packet1.motor_faults = packet_in.motor_faults;
        packet1.link_reconnects = packet_in.link_reconnects;
        packet1.imu_ok = packet_in.imu_ok;
        packet1.range_ok = packet_in.range_ok;
        packet1.fault_code = packet_in.fault_code;
        packet1.flags = packet_in.flags;
        packet1.clock_source = packet_in.clock_source;
        
        mav_array_memcpy(packet1.range_timeouts, packet_in.range_timeouts, sizeof(uint16_t)*4);
        mav_array_memcpy(packet1.i2c_recoveries, packet_in.i2c_recoveries, sizeof(uint16_t)*2);
        mav_array_memcpy(packet1.stack_min_task, packet_in.stack_min_task, sizeof(char)*16);
        mav_array_memcpy(packet1.fault_task, packet_in.fault_task, sizeof(char)*16);
        
#ifdef MAVLINK_STATUS_FLAG_OUT_MAVLINK1
        if (status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
           // cope with extensions
           memset(MAVLINK_MSG_ID_ROSBOT_DIAGNOSTICS_MIN_LEN + (char *)&packet1, 0, sizeof(packet1)-MAVLINK_MSG_ID_ROSBOT_DIAGNOSTICS_MIN_LEN);
        }
#endif
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_diagnostics_encode(system_id, component_id, &msg, &packet1);
    mavlink_msg_rosbot_diagnostics_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_diagnostics_pack(system_id, component_id, &msg , packet1.uptime_ms , packet1.heap_free , packet1.heap_min_free , packet1.imu_errors , packet1.link_tx_dropped , packet1.link_rx_errors , packet1.reset_cause , packet1.cpu_idle , packet1.stack_min_free , packet1.range_timeouts , packet1.i2c_recoveries , packet1.motor_faults , packet1.link_reconnects , packet1.stack_min_task , packet1.imu_ok , packet1.range_ok , packet1.fault_pc , packet1.fault_code , packet1.fault_task , packet1.flags , packet1.clock_source );
    mavlink_msg_rosbot_diagnostics_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_diagnostics_pack_chan(system_id, component_id, MAVLINK_COMM_0, &msg , packet1.uptime_ms , packet1.heap_free , packet1.heap_min_free , packet1.imu_errors , packet1.link_tx_dropped , packet1.link_rx_errors , packet1.reset_cause , packet1.cpu_idle , packet1.stack_min_free , packet1.range_timeouts , packet1.i2c_recoveries , packet1.motor_faults , packet1.link_reconnects , packet1.stack_min_task , packet1.imu_ok , packet1.range_ok , packet1.fault_pc , packet1.fault_code , packet1.fault_task , packet1.flags , packet1.clock_source );
    mavlink_msg_rosbot_diagnostics_decode(&msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

        memset(&packet2, 0, sizeof(packet2));
        mavlink_msg_to_send_buffer(buffer, &msg);
        for (i=0; i<mavlink_msg_get_send_buffer_length(&msg); i++) {
            comm_send_ch(MAVLINK_COMM_0, buffer[i]);
        }
    mavlink_msg_rosbot_diagnostics_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);
        
        memset(&packet2, 0, sizeof(packet2));
    mavlink_msg_rosbot_diagnostics_send(MAVLINK_COMM_1 , packet1.uptime_ms , packet1.heap_free , packet1.heap_min_free , packet1.imu_errors , packet1.link_tx_dropped , packet1.link_rx_errors , packet1.reset_cause , packet1.cpu_idle , packet1.stack_min_free , packet1.range_timeouts , packet1.i2c_recoveries , packet1.motor_faults , packet1.link_reconnects , packet1.stack_min_task , packet1.imu_ok , packet1.range_ok , packet1.fault_pc , packet1.fault_code , packet1.fault_task , packet1.flags , packet1.clock_source );
    mavlink_msg_rosbot_diagnostics_decode(last_msg, &packet2);
        MAVLINK_ASSERT(memcmp(&packet1, &packet2, sizeof(packet1)) == 0);

#ifdef MAVLINK_HAVE_GET_MESSAGE_INFO
    MAVLINK_ASSERT(mavlink_get_message_info_by_name("ROSBOT_DIAGNOSTICS") != NULL);
    MAVLINK_ASSERT(mavlink_get_message_info_by_id(MAVLINK_MSG_ID_ROSBOT_DIAGNOSTICS) != NULL);
#endif
}

static void mavlink_test_rosbot(uint8_t system_id, uint8_t component_id, mavlink_message_t *last_msg)
{
    mavlink_test_rosbot_imu(system_id, component_id, last_msg);
    mavlink_test_rosbot_joint_state(system_id, component_id, last_msg);
    mavlink_test_rosbot_buttons(system_id, component_id, last_msg);
    mavlink_test_rosbot_imu_calibration(system_id, component_id, last_msg);
    mavlink_test_rosbot_power_supply(system_id, component_id, last_msg);
    mavlink_test_rosbot_wheel_setpoints(system_id, component_id, last_msg);
    mavlink_test_rosbot_panel_leds(system_id, component_id, last_msg);
    mavlink_test_rosbot_led_strip(system_id, component_id, last_msg);
    mavlink_test_rosbot_mcu_id(system_id, component_id, last_msg);
    mavlink_test_rosbot_power_board(system_id, component_id, last_msg);
    mavlink_test_rosbot_firmware_id(system_id, component_id, last_msg);
    mavlink_test_rosbot_diagnostics(system_id, component_id, last_msg);
}

#ifdef __cplusplus
}
#endif // __cplusplus
#endif // ROSBOT_TESTSUITE_H
