/*
 * Copyright (c) 2020-2026 ndeadly
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "xbox_one_ble_controller.hpp"
#include "../ble/ble_events.hpp"
#include "../mcmitm_config.hpp"
#include <stratosphere.hpp>

namespace ams::controller {

    namespace {

        // HOGP strips report ids from the data; the input report we forward is report 0x01
        constexpr u8 InputReportId = 0x01;

        // Pads without a Share button may leave out the last byte of the report
        constexpr size_t InputReportSize = sizeof(XboxOneInputReport0x01);
        static_assert(InputReportSize == 16);

        // hid sends rumble at around 60Hz; one GATT write for each saturates the LE link and starves the input
        // notifications. Each write runs the motors for longer than the refresh interval, so a steady rumble
        // needs few writes and still ends by itself if the link stalls.
        constexpr u8 RumbleSustain10ms           = 25;
        constexpr TimeSpan RumbleRefreshInterval = TimeSpan::FromMilliSeconds(180);
        constexpr TimeSpan RumbleMinInterval     = TimeSpan::FromMilliSeconds(32);

    }

    Result XboxOneBleController::HandleInputReport(const u8 *data, size_t size) {
        // Only the 9.0.0+ event layout is filled in; controllers only started using BLE in 2021
        R_UNLESS(hos::GetVersion() >= hos::Version_9_0_0, sf::ResultNotSupported());

        // Anything of another size is a different report (guide, battery) and must not be decoded as sticks
        R_UNLESS((size == InputReportSize) || (size == InputReportSize - 1), svc::ResultInvalidSize());

        std::scoped_lock lk(m_report_lock);

        auto &event = m_event_info.data_report.v9;
        event.res = 0;
        event.proto_mode = 0;
        event.addr = m_address;
        event.pad = 0;
        event.report.size = InputReportSize + 1;
        event.report.data[0] = InputReportId;
        event.report.data[InputReportSize] = 0;
        std::memcpy(&event.report.data[1], data, size);

        XboxOneController::HandleDataReportEvent(&m_event_info);
        R_SUCCEED();
    }

    void XboxOneBleController::ParseInputReport(const u8 *report_buffer, size_t size) {
        XboxOneController::ParseInputReport(report_buffer, size);

        // The Bluetooth LE firmware shuffles the last two button bytes compared to the classic layout the base
        // class decodes: View moved to bit 2 of the second button byte, and the trailing byte that used to hold
        // View now carries the Share button of Series X|S pads.
        auto xbox_report = reinterpret_cast<const XboxOneReportData *>(report_buffer);
        if ((size >= InputReportSize + 1) && (xbox_report->id == InputReportId)) {
            const u8 *buttons = reinterpret_cast<const u8 *>(&xbox_report->input0x01.buttons);
            m_buttons.Assign(SwitchButton::Minus,   (buttons[1] & 0x04) != 0);
            m_buttons.Assign(SwitchButton::Capture, (buttons[2] & 0x01) != 0);

            // The base class maps face buttons by position; go by the letters printed on them if asked to
            if (mitm::GetGlobalConfig()->ble.match_button_labels) {
                m_buttons.Assign(SwitchButton::A, xbox_report->input0x01.buttons.A);
                m_buttons.Assign(SwitchButton::B, xbox_report->input0x01.buttons.B);
                m_buttons.Assign(SwitchButton::X, xbox_report->input0x01.buttons.X);
                m_buttons.Assign(SwitchButton::Y, xbox_report->input0x01.buttons.Y);
            }
        }
    }

    Result XboxOneBleController::SetVibration(const SwitchMotorData *motor_data) {
        const u8 strong = static_cast<u8>(100 * std::max(motor_data->left_motor.low_band_amp, motor_data->right_motor.low_band_amp));
        const u8 weak   = static_cast<u8>(100 * std::max(motor_data->left_motor.high_band_amp, motor_data->right_motor.high_band_amp));

        const os::Tick now = os::GetSystemTick();
        const TimeSpan elapsed = (now - os::Tick(m_last_rumble_tick)).ToTimeSpan();
        const bool changed = (strong != m_last_rumble_strong) || (weak != m_last_rumble_weak);

        if ((strong == 0) && (weak == 0)) {
            // Stopping is never delayed, and only needs saying once
            R_SUCCEED_IF(!changed);
        } else {
            R_SUCCEED_IF(elapsed < (changed ? RumbleMinInterval : RumbleRefreshInterval));
        }

        XboxOneReportData report = {};
        report.id = 0x03;
        report.output0x03.enable             = 0x3;
        report.output0x03.magnitude_strong   = strong;
        report.output0x03.magnitude_weak     = weak;
        report.output0x03.pulse_sustain_10ms = RumbleSustain10ms;

        R_TRY(this->WriteDataReport(&report, sizeof(XboxOneOutputReport0x03) + 1));

        m_last_rumble_strong = strong;
        m_last_rumble_weak   = weak;
        m_last_rumble_tick   = now.GetInt64Value();
        R_SUCCEED();
    }

    Result XboxOneBleController::WriteDataReport(const void *report_buffer, size_t size) {
        // Nothing to write to, or the console is going to sleep and radio activity would wake it
        R_SUCCEED_IF(!m_has_output_report || !ble::events::IsRadioEnabled());

        // Strip the report id: over GATT the characteristic itself identifies the report
        R_UNLESS(size >= 1, svc::ResultInvalidSize());
        auto data = static_cast<const u8 *>(report_buffer);
        R_RETURN(btdrvWriteGattCharacteristic(m_conn_id, m_service_primary, &m_service_id, &m_output_report_id, &data[1], size - 1, BtdrvGattAuthReqType_NoMitm, false));
    }

}
