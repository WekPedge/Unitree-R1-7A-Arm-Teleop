# Keep the vendor checkout intact. Apply the instrumentation when configuring,
# and fail at configure time if an SDK update changes any of the patched lines.
function(_r1_arm_replace_once variable before after)
  string(FIND "${${variable}}" "${before}" first)
  if(first EQUAL -1)
    message(FATAL_ERROR "Incompatible R1-7A SDK (${variable}): missing marker [${before}]")
  endif()
  string(LENGTH "${before}" marker_length)
  math(EXPR marker_end "${first} + ${marker_length}")
  string(SUBSTRING "${${variable}}" "${marker_end}" -1 tail)
  string(FIND "${tail}" "${before}" duplicate)
  if(NOT duplicate EQUAL -1)
    message(FATAL_ERROR "Incompatible R1-7A SDK (${variable}): ambiguous marker [${before}]")
  endif()
  string(SUBSTRING "${${variable}}" 0 "${first}" prefix)
  set("${variable}" "${prefix}${after}${tail}" PARENT_SCOPE)
endfunction()

function(r1_arm_instrument_sdk sdk_dir generated_dir)
  set(header "${sdk_dir}/include/arm_motor_bus.h")
  set(source "${sdk_dir}/src/arm_motor_bus.cpp")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${header}" "${source}")
  file(READ "${header}" sdk_header)
  file(READ "${source}" sdk_source)

  _r1_arm_replace_once(sdk_header "#include <array>" "#include <array>\n#include <chrono>")
  _r1_arm_replace_once(sdk_header
    [=[    uint32_t error_code = 0;
};]=]
    [=[    uint32_t error_code = 0;
    std::chrono::steady_clock::time_point received_at{};
};]=])

  _r1_arm_replace_once(sdk_source "#include <sstream>" "#include <sstream>\n#include <stdexcept>")
  _r1_arm_replace_once(sdk_source
    [=[    void onPacket(const std::vector<uint8_t>& data) {
]=]
    [=[    void onPacket(const std::vector<uint8_t>& data) {
        const auto received_at = std::chrono::steady_clock::now();
]=])
  _r1_arm_replace_once(sdk_source
    [=[            fb_ready[kGripperJointIndex] = true;]=]
    [=[            latest_motor[kGripperJointIndex].received_at = received_at;
            fb_ready[kGripperJointIndex] = true;]=])
  _r1_arm_replace_once(sdk_source
    [=[        fb_ready[joint] = true;]=]
    [=[        latest_motor[joint].received_at = received_at;
        fb_ready[joint] = true;]=])
  _r1_arm_replace_once(sdk_source
    [=[        out[i].error_code = m.error_code;]=]
    [=[        out[i].error_code = m.error_code;
        out[i].received_at = m.received_at;]=])

  _r1_arm_replace_once(sdk_header
    [=[     * On calib load failure: prints error and calls std::exit(1).]=]
    [=[     * Returns false when the serial port or calibration cannot be opened.]=])
  _r1_arm_replace_once(sdk_source
    [=[                  << " — exiting" << std::endl;
        std::exit(1);]=]
    [=[                  << std::endl;
        return false;]=])

  # Keep sending the rest of the round if one write fails, so a failed motor
  # write cannot suppress the stop/hold commands for the remaining motors.
  _r1_arm_replace_once(sdk_source
    [=[void ArmMotorBus::step(const std::array<ArmJointCmd, kArmJointCount>& cmds) {
    if (!isOpen()) {
        return;
    }

    for]=]
    [=[void ArmMotorBus::step(const std::array<ArmJointCmd, kArmJointCount>& cmds) {
    if (!isOpen()) {
        throw std::runtime_error("motor bus is closed");
    }

    std::string first_write_error;
    for]=])
  _r1_arm_replace_once(sdk_source
    [=[            std::cerr << "[ArmMotorBus] write joint " << i
                      << " failed: " << e.what() << std::endl;
        }
    }
}
]=]
    [=[            if (first_write_error.empty()) {
                first_write_error =
                    "write joint " + std::to_string(i) + " failed: " + e.what();
            }
        }
    }
    if (!first_write_error.empty()) {
        throw std::runtime_error(first_write_error);
    }
}
]=])

  # Allow the same half-duplex reply window after a clear packet as after a
  # control packet. The driver schedules subsequent clear rounds separately.
  _r1_arm_replace_once(sdk_source
    [=[void ArmMotorBus::clearFaults() {
    if (!isOpen()) {
        return;
    }
    for]=]
    [=[void ArmMotorBus::clearFaults() {
    if (!isOpen()) {
        throw std::runtime_error("motor bus is closed");
    }
    std::string first_write_error;
    for]=])
  _r1_arm_replace_once(sdk_source
    [=[            impl_->serial.write(pkt);
        } catch (const std::exception& e) {
            std::cerr << "[ArmMotorBus] clearFault joint " << i
                      << " failed: " << e.what() << std::endl;
        }
    }
}
]=]
    [=[            impl_->serial.write(pkt);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        } catch (const std::exception& e) {
            if (first_write_error.empty()) {
                first_write_error =
                    "clear fault for joint " + std::to_string(i) + " failed: " + e.what();
            }
        }
    }
    if (!first_write_error.empty()) {
        throw std::runtime_error(first_write_error);
    }
}
]=])

  file(MAKE_DIRECTORY "${generated_dir}")
  file(CONFIGURE OUTPUT "${generated_dir}/arm_motor_bus.h" CONTENT "${sdk_header}" @ONLY)
  file(CONFIGURE OUTPUT "${generated_dir}/arm_motor_bus.cpp" CONTENT "${sdk_source}" @ONLY)
endfunction()
