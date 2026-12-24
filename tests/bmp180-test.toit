// Copyright (C) 2026 Toit contributors.
// Use of this source code is governed by an MIT-style license that can be found
// in the LICENSE file.

import expect show *
import serial

import ..src.bmp180

/**
Simulates the sensor with the example of the data sheet (page 15).

The result of a conversion is only available after the maximal conversion time.
Before that the registers contain the previous result.
*/
class FakeSensor extends serial.Registers implements serial.Device:
  static CALIBRATION ::= [408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868]
  static CONVERSION-US ::= [4500, 7500, 13500, 25500]
  static UP ::= 23843

  // The uncompensated temperature.
  ut/int := 27898
  result_/ByteArray := #[0x80, 0, 0]
  pending_/ByteArray? := null
  ready-at_/int := 0

  registers -> serial.Registers: return this
  read amount/int -> ByteArray: throw "UNIMPLEMENTED"
  write bytes/ByteArray -> none: throw "UNIMPLEMENTED"

  read-bytes register/int count/int -> ByteArray:
    if register == 0xd0: return #[0x55]
    if 0xaa <= register < 0xc0:
      value := CALIBRATION[(register - 0xaa) / 2]
      return #[(value >> 8) & 0xff, value & 0xff]
    expect-equals 0xf6 register
    if pending_ and Time.monotonic-us >= ready-at_:
      result_ = pending_
      pending_ = null
    return result_[..count]

  write-bytes register/int data/ByteArray -> none:
    expect-equals 0xf4 register
    command := data[0]
    if command == 0x2e:
      pending_ = #[ut >> 8, ut & 0xff, 0]
      ready-at_ = Time.monotonic-us + 4500
    else:
      expect-equals 0x34 (command & 0x3f)
      oversampling := command >> 6
      raw := UP << 8
      pending_ = #[raw >> 16, (raw >> 8) & 0xff, raw & 0xff]
      ready-at_ = Time.monotonic-us + CONVERSION-US[oversampling]

main:
  sensor := FakeSensor
  driver := Driver sensor

  driver.oversampling = 0
  expect 14.9 < driver.read-temperature < 15.1
  expect-equals 69964 driver.read-pressure

  // Calculated with the algorithm of the data sheet for -24.7 and 52.8 degrees.
  sensor.ut = 24000
  expect-equals 63798 driver.read-pressure
  sensor.ut = 33000
  expect-equals 75900 driver.read-pressure
  sensor.ut = 27898

  // More oversampling doesn't change the pressure significantly.
  [1, 2, 3].do:
    driver.oversampling = it
    pressure := driver.read-pressure
    expect 69955 <= pressure <= 69975 --message="oversampling $it: $pressure"
