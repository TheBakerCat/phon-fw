#!/usr/bin/env swift
import CommonCrypto
import CoreBluetooth
import CryptoKit
import Foundation
import IOBluetooth

private enum ToolError: Error, CustomStringConvertible {
    case invalid(String)
    var description: String {
        switch self { case .invalid(let message): return message }
    }
}

private func crc16(_ bytes: some Sequence<UInt8>, initial: UInt16) -> UInt16 {
    var crc = initial
    for byte in bytes {
        crc ^= UInt16(byte) << 8
        for _ in 0..<8 {
            crc = (crc & 0x8000) != 0 ? (crc &<< 1) ^ 0x1021 : crc &<< 1
        }
    }
    return crc
}

private func read16(_ bytes: [UInt8], _ offset: Int) -> UInt16 {
    UInt16(bytes[offset]) | UInt16(bytes[offset + 1]) << 8
}

private func read32(_ bytes: [UInt8], _ offset: Int) -> UInt32 {
    UInt32(read16(bytes, offset)) | UInt32(read16(bytes, offset + 2)) << 16
}

private func append16(_ value: UInt16, to bytes: inout [UInt8]) {
    bytes.append(UInt8(truncatingIfNeeded: value))
    bytes.append(UInt8(truncatingIfNeeded: value >> 8))
}

private func append32(_ value: UInt32, to bytes: inout [UInt8]) {
    append16(UInt16(truncatingIfNeeded: value), to: &bytes)
    append16(UInt16(truncatingIfNeeded: value >> 16), to: &bytes)
}

private func read64(_ bytes: [UInt8], _ offset: Int) -> UInt64 {
    UInt64(read32(bytes, offset)) | (UInt64(read32(bytes, offset + 4)) << 32)
}

private struct Image {
    let payload: [UInt8]
    let ecrc: UInt16
    let digest: [UInt8]
    let signature: [UInt8]

    init(path: String, publicHeader: String, expectedChipKey: UInt16 = 0x3496) throws {
        let bytes = [UInt8](try Data(contentsOf: URL(fileURLWithPath: path)))
        guard bytes.count > 128, Array(bytes[0..<8]) == [0x50, 0x48, 0x4f, 0x4e, 0x4f, 0x54, 0x41, 0x01],
              Array(bytes[8..<16]) == [0x4e, 0x38, 0x30, 0x37, 0x4c, 0x4a, 0, 0] else {
            throw ToolError.invalid("Invalid PHONOTA magic or hardware ID")
        }
        let length = Int(read32(bytes, 20))
        guard length <= 0x0f7000, length == bytes.count - 128 else {
            throw ToolError.invalid("Invalid OTA payload length")
        }
        guard crc16(bytes[0..<30], initial: 0) == read16(bytes, 30) else {
            throw ToolError.invalid("Invalid OTA header CRC")
        }
        let ciphertext = Array(bytes[128...])
        let encryptedCRC = read16(bytes, 24)
        guard crc16(ciphertext, initial: 0) == encryptedCRC else {
            throw ToolError.invalid("Invalid ciphertext CRC")
        }
        let chipKey = read16(bytes, 28)
        guard chipKey == expectedChipKey else {
            throw ToolError.invalid("Unexpected flash cipher key (expected 0x\(String(expectedChipKey, radix: 16)), got 0x\(String(chipKey, radix: 16)))")
        }
        var plainCRC: UInt16 = 0
        for offset in stride(from: 0, to: ciphertext.count, by: 32) {
            var key = chipKey ^ UInt16(truncatingIfNeeded: offset >> 2)
            var block: [UInt8] = []
            for byte in ciphertext[offset..<min(offset + 32, ciphertext.count)] {
                block.append(byte ^ UInt8(truncatingIfNeeded: key))
                key = (key & 0x8000) != 0 ? (key &<< 1) ^ 0x1021 : key &<< 1
            }
            plainCRC = crc16(block, initial: plainCRC)
        }
        guard plainCRC == read16(bytes, 26) else {
            throw ToolError.invalid("Invalid plaintext CRC")
        }
        let hash = SHA256.hash(data: Data(ciphertext))
        guard Array(hash) == Array(bytes[32..<64]) else {
            throw ToolError.invalid("Invalid ciphertext SHA-256")
        }

        let header = try String(contentsOfFile: publicHeader, encoding: .utf8)
        let regex = try NSRegularExpression(pattern: "0x([0-9a-fA-F]{2})u")
        let range = NSRange(header.startIndex..., in: header)
        let keyBytes = regex.matches(in: header, range: range).compactMap { match -> UInt8? in
            guard let span = Range(match.range(at: 1), in: header) else { return nil }
            return UInt8(header[span], radix: 16)
        }
        guard keyBytes.count == 64 else { throw ToolError.invalid("Public header must contain 64 key bytes") }
        let publicKey = try P256.Signing.PublicKey(x963Representation: Data([0x04] + keyBytes))
        let signatureBytes = Array(bytes[64..<128])
        let signature = try P256.Signing.ECDSASignature(rawRepresentation: Data(signatureBytes))
        guard publicKey.isValidSignature(signature, for: hash) else {
            throw ToolError.invalid("OTA signature does not match the public key")
        }
        payload = ciphertext
        ecrc = encryptedCRC
        digest = Array(hash)
        self.signature = signatureBytes
        print("Verified signed OTA, payload \(payload.count) bytes")
    }

    var begin: [UInt8] {
        var result: [UInt8] = []
        append32(UInt32(payload.count), to: &result)
        append16(ecrc, to: &result)
        result.append(1)
        result += digest
        result += signature
        return result
    }
}

private let serviceUUID = CBUUID(string: "50484F4E-5334-3000-0001-000000000000")
private let commandUUID = CBUUID(string: "50484F4E-5334-3000-0002-000000000000")

private func frame(sequence: UInt8, opcode: UInt8, payload: [UInt8]) -> Data {
    var result: [UInt8] = [0x50, 0x48, 1, sequence, opcode]
    append16(UInt16(payload.count), to: &result)
    result += payload
    append16(crc16(result, initial: 0xffff), to: &result)
    return Data(result)
}

private final class Uploader: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate {
    private let image: Image?
    private let upload: Bool
    private let smartAncCheck: Bool
    private var smartStep = 0
    private var savedSmartCfg: [UInt8] = []
    private var firstDmaFrames: UInt32 = 0
    private var manager: CBCentralManager!
    private var device: CBPeripheral?
    private var command: CBCharacteristic?
    private var sequence: UInt8 = 0
    private var pendingOpcode: UInt8?
    private var writeComplete = false
    private var response: [UInt8]?
    private var responseStatus: UInt8 = 0
    private var offset = 0
    private var sentUntil = 0
    private var chunkLimit = 0
    private var lastPercent = -1
    private var timer: Timer?
    private var cachedReadTimer: Timer?
    private var otaJob: (opcode: UInt8, deadline: TimeInterval)?
    private var reportedJob = false

    init(image: Image?, upload: Bool, smartAncCheck: Bool = false) {
        self.image = image
        self.upload = upload
        self.smartAncCheck = smartAncCheck
        super.init()
        manager = CBCentralManager(delegate: self, queue: nil)
        armTimeout(seconds: 30, stage: "waiting for Bluetooth")
    }

    private func fail(_ message: String) -> Never {
        fputs("Error: \(message)\n", stderr)
        if let device { manager.cancelPeripheralConnection(device) }
        exit(1)
    }

    private func armTimeout(seconds: TimeInterval, stage: String) {
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: seconds, repeats: false) { [weak self] _ in
            self?.fail("Timed out \(stage)")
        }
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            if let connected = central.retrieveConnectedPeripherals(withServices: [serviceUUID]).first {
                print("Found connected Phon service UUID, connectability already connected")
                connect(connected)
            } else {
                print("Searching for Phon service UUID")
                central.scanForPeripherals(withServices: nil)
                armTimeout(seconds: 30, stage: "searching for Phon S40")
            }
        case .unauthorized: fail("Bluetooth permission is required")
        case .poweredOff, .unsupported: fail("Bluetooth is unavailable")
        default: break
        }
    }

    func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard device == nil else { return }
        let advertisedServices = advertisementData[CBAdvertisementDataServiceUUIDsKey] as? [CBUUID] ?? []
        let overflowServices = advertisementData[CBAdvertisementDataOverflowServiceUUIDsKey] as? [CBUUID] ?? []
        guard advertisedServices.contains(serviceUUID) || overflowServices.contains(serviceUUID) else { return }
        let connectable = (advertisementData[CBAdvertisementDataIsConnectable] as? NSNumber)?.boolValue
        guard connectable != false else { return }
        print("Matched Phon service UUID, connectability \(connectable == true ? "yes" : "unknown")")
        connect(peripheral)
    }

    private func connect(_ peripheral: CBPeripheral) {
        device = peripheral
        manager.stopScan()
        peripheral.delegate = self
        manager.connect(peripheral)
        armTimeout(seconds: 30, stage: "connecting to Phon S40")
    }

    func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        peripheral.discoverServices([serviceUUID])
        armTimeout(seconds: 30, stage: "discovering the Phon service")
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral, error: Error?) {
        fail("Connection failed")
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral, error: Error?) {
        let opcode = pendingOpcode ?? otaJob?.opcode
        let operation = opcode.map { "0x" + String($0, radix: 16) } ?? "none"
        let total = image?.payload.count ?? 0
        let result = opcode == 0x32 ? ". Finalization result unknown. Check the bank before retrying." : ""
        fail("Headset disconnected, opcode \(operation), offset \(offset)/\(total)\(result)")
    }

    func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard error == nil, let service = peripheral.services?.first(where: { $0.uuid == serviceUUID }) else {
            fail("Phon service unavailable")
        }
        peripheral.discoverCharacteristics([commandUUID], for: service)
        armTimeout(seconds: 30, stage: "discovering the command characteristic")
    }

    func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard error == nil, let cmd = service.characteristics?.first(where: { $0.uuid == commandUUID }),
              cmd.properties.contains(.write), cmd.properties.contains(.notify) else {
            fail("Phon command characteristic unavailable")
        }
        command = cmd
        peripheral.setNotifyValue(true, for: cmd)
        armTimeout(seconds: 30, stage: "enabling command notifications")
    }

    func peripheral(_ peripheral: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic,
                    error: Error?) {
        guard characteristic.uuid == commandUUID, error == nil, characteristic.isNotifying else {
            fail("Could not enable command responses")
        }
        let withoutResponseLimit = peripheral.maximumWriteValueLength(for: .withoutResponse)
        let withResponseLimit = peripheral.maximumWriteValueLength(for: .withResponse)
        let writeLimit = min(withoutResponseLimit, withResponseLimit)
        guard writeLimit >= 112 else {
            fail("Negotiated ATT value limit \(writeLimit) is smaller than 112")
        }
        chunkLimit = min(writeLimit - 13, 499)
        print("Connected, ATT value limit \(writeLimit)")
        send(opcode: 0x01, payload: [])
    }

    private func send(opcode: UInt8, payload: [UInt8]) {
        guard let device, let command, pendingOpcode == nil else { fail("Invalid command state") }
        let remaining = otaJob.map { $0.deadline - ProcessInfo.processInfo.systemUptime }
        if opcode == otaJob?.opcode {
            guard let remaining, remaining > 0 else { fail("OTA job timed out") }
        }
        sequence &+= 1
        pendingOpcode = opcode
        response = nil
        responseStatus = 0
        writeComplete = false
        device.writeValue(frame(sequence: sequence, opcode: opcode, payload: payload),
                          for: command, type: .withResponse)
        armTimeout(seconds: remaining ?? 30,
                   stage: "waiting for command 0x\(String(opcode, radix: 16))")
    }

    func peripheral(_ peripheral: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        guard characteristic.uuid == commandUUID, let opcode = pendingOpcode else { return }
        guard error == nil else { fail("Command write failed") }
        writeComplete = true
        if response == nil {
            let expectedSequence = sequence
            cachedReadTimer?.invalidate()
            cachedReadTimer = Timer.scheduledTimer(withTimeInterval: 1, repeats: false) { [weak self] _ in
                guard let self, self.pendingOpcode == opcode, self.sequence == expectedSequence,
                      self.response == nil else { return }
                peripheral.readValue(for: characteristic)
            }
        }
        advance()
    }

    func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard characteristic.uuid == commandUUID, let expected = pendingOpcode else { return }
        guard error == nil, let value = characteristic.value else { fail("Command response failed") }
        let bytes = [UInt8](value)
        guard bytes.count >= 10, bytes[0] == 0x50, bytes[1] == 0x48, bytes[2] == 1,
              Int(read16(bytes, 5)) + 9 == bytes.count,
              crc16(bytes.dropLast(2), initial: 0xffff) == read16(bytes, bytes.count - 2) else {
            fail("Invalid command response")
        }
        guard bytes[3] == sequence, bytes[4] == (expected | 0x80) else { return }
        let status = bytes[7]
        guard status == 0 || (expected == otaJob?.opcode && status == 0x0a && bytes.count == 10) else {
            fail("Firmware rejected command 0x\(String(expected, radix: 16)) with status \(status)")
        }
        cachedReadTimer?.invalidate()
        responseStatus = status
        response = Array(bytes[8..<(bytes.count - 2)])
        advance()
    }

    private func printTelem(_ tag: String, _ r: [UInt8]) {
        guard r.count >= 24 else { fail("Telem payload truncated: \(r.count)") }
        let ff = read16(r, 0)
        let fb = read16(r, 2)
        let lf = Int8(bitPattern: r[4])
        let hf = Int8(bitPattern: r[5])
        let humHz = read16(r, 8)
        let dma = read32(r, 20)
        print("[\(tag)] ff=\(ff) fb=\(fb) lf=\(lf)dB hf=\(hf)dB wind=\(r[6])% hood=\(r[7])% hum=\(humHz)Hz(\(r[10])) flags=0x\(String(r[11], radix: 16)) seal=\(r[12])%/\(r[13])% dma=\(dma)")
    }

    private func delaySend(_ seconds: TimeInterval, opcode: UInt8, payload: [UInt8]) {
        armTimeout(seconds: seconds + 10, stage: "smart-anc step \(smartStep)")
        _ = Timer.scheduledTimer(withTimeInterval: seconds, repeats: false) { [weak self] _ in
            self?.send(opcode: opcode, payload: payload)
        }
    }

    private func advanceSmartAnc(reply: [UInt8]) {
        switch smartStep {
        case 0:
            guard reply.count >= 24 else { fail("Device state is truncated") }
            print("Device ready, bank \(reply[3]), battery \(reply[4])%, fw \(reply[0]).\(reply[1]).\(reply[2]), anc_mode=\(reply[12])")
            smartStep = 1
            send(opcode: 0x35, payload: [])
        case 1:
            print("[0x35 CrashDump] len=\(reply.count) bytes")
            smartStep = 2
            send(opcode: 0x05, payload: [])
        case 2:
            guard reply.count >= 16 else { fail("Capabilities truncated: \(reply.count)") }
            let model = read16(reply, 0)
            let feats = read64(reply, 8)
            print("[0x05 Caps] model=\(model) codecs=0x\(String(reply[6], radix: 16)) feats=0x\(String(feats, radix: 16))")
            guard (feats & (1 << 20)) != 0, (feats & (1 << 22)) != 0, (feats & (1 << 26)) != 0 else {
                fail("Missing Smart ANC feature bits in 0x05 response")
            }
            smartStep = 3
            send(opcode: 0x22, payload: [])
        case 3:
            guard reply.count == 24 else { fail("0x22 cfg len=\(reply.count)") }
            savedSmartCfg = reply
            print("[0x22 SmartCfg] qr=\(reply[0]) wind=\(reply[6]) hood=\(reply[8]) shock=\(reply[10]) hum=\(reply[12])(\(read16(reply, 13))ms) trans=\(reply[17]) speak=\(reply[20])")
            smartStep = 4
            send(opcode: 0x24, payload: [0, 1, 40, 0])
        case 4:
            guard reply.count == 12 else { fail("0x24 fit rsp len=\(reply.count)") }
            print("[0x24 FitStatus] state=\(reply[0]) flags=0x\(String(reply[1], radix: 16)) seal=\(reply[3])%/\(reply[4])%")
            smartStep = 5
            send(opcode: 0x02, payload: [3, 3, 1]) // ANC_ADAPTIVE + DEEP + WIND
        case 5:
            print("[0x02] ANC_ADAPTIVE + WIND enabled -> waiting 650 ms settle + DMA...")
            smartStep = 6
            delaySend(0.65, opcode: 0x23, payload: [])
        case 6:
            printTelem("0x23 Adaptive #1", reply)
            firstDmaFrames = read32(reply, 20)
            smartStep = 7
            delaySend(0.25, opcode: 0x23, payload: [])
        case 7:
            printTelem("0x23 Adaptive #2", reply)
            let secondDma = read32(reply, 20)
            let delta = secondDma &- firstDmaFrames
            print("[DMA Rate Check] delta_frames=\(delta) in ~250ms")
            guard delta > 4000 else { fail("ANC 4-ch DMA did not advance as expected (\(delta))") }
            var geek = savedSmartCfg
            geek[0] = 0 // MANUAL_GEEK
            geek[1] = UInt8(14000 & 0xff); geek[2] = UInt8(14000 >> 8)
            geek[3] = UInt8(6554 & 0xff);  geek[4] = UInt8(6554 >> 8)
            geek[8] = 2 // HOOD_ON
            smartStep = 8
            send(opcode: 0x21, payload: geek)
        case 8:
            print("[0x21] Manual Geek (FF=14000, FB=6554) + Hood=ON applied")
            smartStep = 9
            delaySend(0.25, opcode: 0x23, payload: [])
        case 9:
            printTelem("0x23 Geek+Hood", reply)
            guard (reply[11] & 0x04) != 0 else { fail("Expected hood_mitigating flag (0x04) active") }
            smartStep = 10
            send(opcode: 0x02, payload: [2, 3, 0]) // TRANSPARENCY
        case 10:
            var tr = savedSmartCfg
            tr[17] = 1 // VOICE_BOOST
            smartStep = 11
            send(opcode: 0x21, payload: tr)
        case 11:
            print("[0x02/0x21] Transparency Voice Boost enabled -> waiting 550 ms...")
            smartStep = 12
            delaySend(0.55, opcode: 0x23, payload: [])
        case 12:
            printTelem("0x23 VoiceBoost", reply)
            smartStep = 13
            send(opcode: 0x21, payload: savedSmartCfg)
        case 13:
            smartStep = 14
            send(opcode: 0x02, payload: [0, 3, 0]) // ANC_OFF restore
        default:
            print("[Restore] Saved Smart ANC config + ANC_OFF restored")
            print("SMART_ANC_CHECK PASS")
            exit(0)
        }
    }

    private func advance() {
        guard writeComplete, let reply = response, let opcode = pendingOpcode else { return }
        let status = responseStatus
        pendingOpcode = nil
        timer?.invalidate()
        if smartAncCheck {
            advanceSmartAnc(reply: reply)
            return
        }
        if status == 0x0a, let job = otaJob {
            if !reportedJob {
                print(job.opcode == 0x30 ? "Preparing OTA on headset" : "Verifying OTA on headset")
                reportedJob = true
            }
            let remaining = job.deadline - ProcessInfo.processInfo.systemUptime
            guard remaining > 0 else { fail("OTA job timed out") }
            armTimeout(seconds: remaining, stage: "waiting for headset OTA job")
            _ = Timer.scheduledTimer(withTimeInterval: 0.25, repeats: false) { [weak self] _ in
                self?.send(opcode: job.opcode, payload: [])
            }
            return
        }
        switch opcode {
        case 0x01:
            guard reply.count >= 24 else { fail("Device state is truncated") }
            print("Device ready, bank \(reply[3]), battery \(reply[4])%")
            if upload, let image {
                startOTAJob(opcode: 0x30, payload: image.begin)
            } else {
                print("Preflight passed")
                exit(0)
            }
        case 0x30:
            otaJob = nil
            guard reply.count == 4, read16(reply, 0) > 0, read16(reply, 2) > 0 else {
                fail("Invalid OTA session limits")
            }
            chunkLimit = min(chunkLimit, Int(read16(reply, 2)))
            sendNextChunk()
        case 0x31:
            guard let image else { fail("No OTA image loaded") }
            guard reply.count == 4, Int(read32(reply, 0)) == sentUntil else {
                fail("Unexpected OTA write offset")
            }
            offset = sentUntil
            let percent = offset * 100 / image.payload.count
            if percent >= lastPercent + 5 || percent == 100 {
                print("OTA \(percent)% (\(offset)/\(image.payload.count))")
                lastPercent = percent
            }
            if offset == image.payload.count {
                sendNextChunk()
            } else {
                // Give both cores time to run between NOR operations.
                _ = Timer.scheduledTimer(withTimeInterval: 0.01, repeats: false) { [weak self] _ in
                    self?.sendNextChunk()
                }
            }
        case 0x32:
            guard let image else { fail("No OTA image loaded") }
            guard reply.count == 4, Int(read32(reply, 0)) == image.payload.count else {
                fail("Unexpected OTA finalize offset")
            }
            print("OTA finalized. Power cycle the headset to boot the new bank.")
            exit(0)
        default:
            fail("Unexpected response")
        }
    }

    private func startOTAJob(opcode: UInt8, payload: [UInt8]) {
        otaJob = (opcode, ProcessInfo.processInfo.systemUptime + 120)
        reportedJob = false
        send(opcode: opcode, payload: payload)
    }

    private func sendNextChunk() {
        guard let image else { fail("No OTA image loaded") }
        if offset == image.payload.count {
            startOTAJob(opcode: 0x32, payload: [])
            return
        }
        // Both bank payloads start 32 bytes into a 256-byte NOR page.
        let pageRemaining = 256 - ((offset + 32) % 256)
        sentUntil = min(offset + min(chunkLimit, pageRemaining), image.payload.count)
        var payload: [UInt8] = []
        append32(UInt32(offset), to: &payload)
        payload += image.payload[offset..<sentUntil]
        send(opcode: 0x31, payload: payload)
    }
}

private let gfpServiceUUID    = CBUUID(string: "FE2C")
private let disServiceUUID    = CBUUID(string: "180A")
private let fwRevCharUUID     = CBUUID(string: "2A26")
private let gfpModelCharUUID  = CBUUID(string: "FE2C1233-8366-4814-8EB0-01DE32100BEA")
private let gfpKbpCharUUID    = CBUUID(string: "FE2C1234-8366-4814-8EB0-01DE32100BEA")
private let gfpPasskeyUUID    = CBUUID(string: "FE2C1235-8366-4814-8EB0-01DE32100BEA")
private let gfpAccountKeyUUID = CBUUID(string: "FE2C1236-8366-4814-8EB0-01DE32100BEA")

private func hexString(_ bytes: some Sequence<UInt8>, sep: String = "") -> String {
    bytes.map { String(format: "%02x", $0) }.joined(separator: sep)
}

private func parseHexBytes(_ raw: String) throws -> [UInt8] {
    var cleaned = raw.trimmingCharacters(in: .whitespacesAndNewlines)
    if cleaned.hasPrefix("0x") || cleaned.hasPrefix("0X") {
        cleaned.removeFirst(2)
    }
    cleaned = cleaned.replacingOccurrences(of: ":", with: "")
                     .replacingOccurrences(of: "-", with: "")
                     .replacingOccurrences(of: " ", with: "")
    guard !cleaned.isEmpty, cleaned.count % 2 == 0 else {
        throw ToolError.invalid("Invalid hex string length")
    }
    var out: [UInt8] = []
    out.reserveCapacity(cleaned.count / 2)
    var idx = cleaned.startIndex
    while idx < cleaned.endIndex {
        let next = cleaned.index(idx, offsetBy: 2)
        guard let b = UInt8(cleaned[idx..<next], radix: 16) else {
            throw ToolError.invalid("Invalid hex byte '\(cleaned[idx..<next])'")
        }
        out.append(b)
        idx = next
    }
    return out
}

private func parseGfpModelId(_ raw: String) throws -> [UInt8] {
    let bytes = try parseHexBytes(raw)
    guard bytes.count == 3, (bytes[0] | bytes[1] | bytes[2]) != 0 else {
        throw ToolError.invalid("Model ID must be 3 non-zero bytes (6 hex chars)")
    }
    return bytes
}

private func parseGfpPrivateKey(_ raw: String) throws -> P256.KeyAgreement.PrivateKey {
    let trimmed = raw.trimmingCharacters(in: .whitespacesAndNewlines)
    let keyBytes: [UInt8]
    if let b64 = Data(base64Encoded: trimmed), b64.count == 32 {
        keyBytes = [UInt8](b64)
    } else {
        let hex = try parseHexBytes(trimmed)
        guard hex.count == 32 else {
            throw ToolError.invalid("Fast Pair Anti-Spoofing Private Key must decode to 32 bytes (Base64 or 64-hex)")
        }
        keyBytes = hex
    }
    return try P256.KeyAgreement.PrivateKey(rawRepresentation: Data(keyBytes))
}

private func parseProviderMac(_ raw: String) throws -> [UInt8] {
    let bytes = try parseHexBytes(raw)
    guard bytes.count == 6 else {
        throw ToolError.invalid("Provider MAC must be 6 bytes (e.g. AA:BB:CC:DD:EE:FF)")
    }
    return bytes
}

private func aes128ECB(encrypt: Bool, key: [UInt8], block: [UInt8]) throws -> [UInt8] {
    guard key.count == 16, block.count == 16 else {
        throw ToolError.invalid("AES-128-ECB requires 16-byte key and 16-byte block")
    }
    var out = [UInt8](repeating: 0, count: 16)
    var moved: Int = 0
    let status = key.withUnsafeBytes { keyPtr in
        block.withUnsafeBytes { inPtr in
            out.withUnsafeMutableBytes { outPtr in
                CCCrypt(
                    CCOperation(encrypt ? kCCEncrypt : kCCDecrypt),
                    CCAlgorithm(kCCAlgorithmAES128),
                    CCOptions(kCCOptionECBMode),
                    keyPtr.baseAddress, 16,
                    nil,
                    inPtr.baseAddress, 16,
                    outPtr.baseAddress, 16,
                    &moved
                )
            }
        }
    }
    guard status == kCCSuccess, moved == 16 else {
        throw ToolError.invalid("AES-128-ECB failed with status \(status)")
    }
    return out
}

private func deriveGfpsSession(antiSpoofPriv: P256.KeyAgreement.PrivateKey) throws -> (aesKey: [UInt8], seekerPubXY64: [UInt8]) {
    let seekerPriv = P256.KeyAgreement.PrivateKey()
    let antiSpoofPub = antiSpoofPriv.publicKey
    let shared = try seekerPriv.sharedSecretFromKeyAgreement(with: antiSpoofPub)
    let checkShared = try antiSpoofPriv.sharedSecretFromKeyAgreement(with: seekerPriv.publicKey)
    guard shared == checkShared else {
        throw ToolError.invalid("ECDH P-256 shared secret self-check mismatch")
    }
    let sharedX = shared.withUnsafeBytes { [UInt8]($0) }
    guard sharedX.count == 32 else {
        throw ToolError.invalid("Unexpected P-256 shared secret length \(sharedX.count)")
    }
    let digest = Array(SHA256.hash(data: Data(sharedX)))
    let aesKey = Array(digest[0..<16])
    let x963 = [UInt8](seekerPriv.publicKey.x963Representation)
    guard x963.count == 65, x963[0] == 0x04 else {
        throw ToolError.invalid("Unexpected uncompressed P-256 public key representation")
    }
    return (aesKey, Array(x963[1..<65]))
}

private final class ClassicInquiryHelper: NSObject, IOBluetoothDeviceInquiryDelegate {
    private let targetName: String
    private var foundMac: [UInt8]?
    private var done = false

    init(targetName: String) {
        self.targetName = targetName.lowercased()
        super.init()
    }

    func deviceInquiryDeviceFound(_ sender: IOBluetoothDeviceInquiry!, device: IOBluetoothDevice!) {
        guard let device else { return }
        let devName = (device.name ?? "").lowercased()
        if devName.contains(targetName), let addrStr = device.addressString,
           let mac = try? parseProviderMac(addrStr) {
            foundMac = mac
            done = true
            sender.stop()
        }
    }

    func deviceInquiryComplete(_ sender: IOBluetoothDeviceInquiry!, error: IOReturn, aborted: Bool) {
        done = true
    }

    func resolve(timeoutSeconds: TimeInterval = 3.0) -> [UInt8]? {
        if let paired = IOBluetoothDevice.pairedDevices() as? [IOBluetoothDevice] {
            for dev in paired {
                if (dev.name ?? "").lowercased().contains(targetName),
                   let addrStr = dev.addressString,
                   let mac = try? parseProviderMac(addrStr) {
                    return mac
                }
            }
        }
        guard let inq = IOBluetoothDeviceInquiry(delegate: self) else { return nil }
        inq.inquiryLength = 3
        inq.updateNewDeviceNames = true
        guard inq.start() == kIOReturnSuccess else { return nil }
        let deadline = Date().addingTimeInterval(timeoutSeconds)
        while !done && Date() < deadline {
            RunLoop.current.run(mode: .default, before: Date().addingTimeInterval(0.05))
        }
        if !done { inq.stop() }
        return foundMac
    }
}

private final class GfpVerifier: NSObject, CBCentralManagerDelegate, CBPeripheralDelegate {
    private enum Stage {
        case scanning
        case connecting
        case discoveringServices
        case discoveringChars
        case readingModelAndFw
        case enablingNotifications
        case awaitingKbpResponse
        case awaitingPasskeyResponse
        case awaitingAccountKeyWrite
        case done
    }

    private let expectedModel: [UInt8]?
    private let antiSpoofKey: P256.KeyAgreement.PrivateKey?
    private var providerAddrBE: [UInt8]?
    private let targetName: String
    private var manager: CBCentralManager!
    private var peripheral: CBPeripheral?
    private var timer: Timer?
    private var stage: Stage = .scanning

    private var advFe2cBytes: [UInt8] = []
    private var pendingServices = 0
    private var modelChar: CBCharacteristic?
    private var kbpChar: CBCharacteristic?
    private var passkeyChar: CBCharacteristic?
    private var accountKeyChar: CBCharacteristic?
    private var fwRevChars: [CBCharacteristic] = []
    private var readModelBytes: [UInt8]?
    private var readFwStrings: [String] = []
    private var pendingReads = 0
    private var pendingNotifySubs = 0

    private var aesKey: [UInt8] = []
    private var seekerPubXY64: [UInt8] = []
    private let testPasskeyBytes: [UInt8] = [0x07, 0xA1, 0x20] // 500000

    init(expectedModel: [UInt8]?, antiSpoofKey: P256.KeyAgreement.PrivateKey?, providerAddrBE: [UInt8]?, targetName: String = "Phon-S40") {
        self.expectedModel = expectedModel
        self.antiSpoofKey = antiSpoofKey
        self.providerAddrBE = providerAddrBE
        self.targetName = targetName
        super.init()
        manager = CBCentralManager(delegate: self, queue: nil)
        armTimeout(25, "waiting for Bluetooth")
    }

    private func fail(_ msg: String) -> Never {
        fputs("Error: [GFP] \(msg)\n", stderr)
        if let peripheral { manager.cancelPeripheralConnection(peripheral) }
        exit(1)
    }

    private func armTimeout(_ seconds: TimeInterval, _ label: String) {
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: seconds, repeats: false) { [weak self] _ in
            self?.fail("Timed out \(label)")
        }
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            print("[GFP] Scanning for 0xFE2C Google Fast Pair advertisement...")
            central.scanForPeripherals(withServices: nil,
                                       options: [CBCentralManagerScanOptionAllowDuplicatesKey: true])
            armTimeout(20, "scanning for 0xFE2C advertisement")
        case .unauthorized: fail("Bluetooth permission is required")
        case .poweredOff, .unsupported: fail("Bluetooth is unavailable")
        default: break
        }
    }

    func centralManager(_ central: CBCentralManager, didDiscover p: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard stage == .scanning, peripheral == nil else { return }
        guard let svcData = advertisementData[CBAdvertisementDataServiceDataKey] as? [CBUUID: Data],
              let fe2cData = svcData[gfpServiceUUID] else { return }
        let fe2c = [UInt8](fe2cData)
        guard !fe2c.isEmpty else { return }
        if let expectedModel, fe2c.count == 3, fe2c != expectedModel {
            return
        }
        let connectable = (advertisementData[CBAdvertisementDataIsConnectable] as? NSNumber)?.boolValue ?? true
        guard connectable else { return }

        let txDbm = (advertisementData[CBAdvertisementDataTxPowerLevelKey] as? NSNumber)?.intValue
        let localName = (advertisementData[CBAdvertisementDataLocalNameKey] as? String) ?? (p.name ?? "unnamed")
        let txStr = txDbm.map { "\($0) dBm" } ?? "n/a"
        print("[GFP ADV] FE2C=0x\(hexString(fe2c)) (\(fe2c.count)B) rssi=\(RSSI.intValue) dBm txPower=\(txStr) connectable=yes name=\"\(localName)\"")
        if let expectedModel, fe2c.count == 3 {
            print("[GFP ADV] Discoverable 3-byte Model ID matches 0x\(hexString(expectedModel))")
        }

        advFe2cBytes = fe2c
        peripheral = p
        stage = .connecting
        central.stopScan()
        p.delegate = self
        central.connect(p, options: nil)
        armTimeout(15, "connecting to Fast Pair peripheral")
    }

    func centralManager(_ central: CBCentralManager, didConnect p: CBPeripheral) {
        stage = .discoveringServices
        p.discoverServices([gfpServiceUUID, disServiceUUID])
        armTimeout(15, "discovering 0xFE2C & 0x180A services")
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect p: CBPeripheral, error: Error?) {
        fail("Failed to connect: \(error?.localizedDescription ?? "unknown")")
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral p: CBPeripheral, error: Error?) {
        guard stage != .done else { return }
        fail("Disconnected during \(stage): \(error?.localizedDescription ?? "closed")")
    }

    func peripheral(_ p: CBPeripheral, didDiscoverServices error: Error?) {
        guard error == nil, let services = p.services else {
            fail("Service discovery failed: \(error?.localizedDescription ?? "no services")")
        }
        guard let fe2cSvc = services.first(where: { $0.uuid == gfpServiceUUID }) else {
            fail("Primary Service 0xFE2C not found in GATT database")
        }
        stage = .discoveringChars
        pendingServices = 1
        p.discoverCharacteristics([gfpModelCharUUID, gfpKbpCharUUID, gfpPasskeyUUID, gfpAccountKeyUUID, fwRevCharUUID],
                                  for: fe2cSvc)
        if let disSvc = services.first(where: { $0.uuid == disServiceUUID }) {
            pendingServices += 1
            p.discoverCharacteristics([fwRevCharUUID], for: disSvc)
        }
        armTimeout(15, "discovering GFPS characteristics")
    }

    func peripheral(_ p: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard error == nil else {
            fail("Characteristic discovery failed on \(service.uuid): \(error!.localizedDescription)")
        }
        for ch in service.characteristics ?? [] {
            switch ch.uuid {
            case gfpModelCharUUID:  modelChar = ch
            case gfpKbpCharUUID:    kbpChar = ch
            case gfpPasskeyUUID:    passkeyChar = ch
            case gfpAccountKeyUUID: accountKeyChar = ch
            case fwRevCharUUID:     fwRevChars.append(ch)
            default: break
            }
        }
        pendingServices -= 1
        guard pendingServices == 0 else { return }

        guard let modelChar, let kbpChar, let passkeyChar, let accountKeyChar else {
            fail("Missing required GFPS characteristics (FE2C1233..FE2C1236)")
        }
        _ = (passkeyChar, accountKeyChar, kbpChar)
        guard !fwRevChars.isEmpty else {
            fail("Missing Firmware Revision (0x2A26) characteristic")
        }

        stage = .readingModelAndFw
        pendingReads = 1 + fwRevChars.count
        p.readValue(for: modelChar)
        for fwCh in fwRevChars {
            p.readValue(for: fwCh)
        }
        armTimeout(15, "reading FE2C1233 Model ID and 0x2A26 Firmware Revision")
    }

    private func startNotificationsAndHandshake(_ p: CBPeripheral) {
        guard let kbpChar else { fail("Missing FE2C1234 characteristic") }
        stage = .enablingNotifications
        pendingNotifySubs = 1
        p.setNotifyValue(true, for: kbpChar)
        if antiSpoofKey != nil, let passkeyChar {
            pendingNotifySubs += 1
            p.setNotifyValue(true, for: passkeyChar)
        }
        armTimeout(15, "subscribing to GFPS notifications")
    }

    func peripheral(_ p: CBPeripheral, didUpdateNotificationStateFor characteristic: CBCharacteristic, error: Error?) {
        guard error == nil, characteristic.isNotifying else {
            fail("CCCD subscribe failed on \(characteristic.uuid): \(error?.localizedDescription ?? "not notifying")")
        }
        pendingNotifySubs -= 1
        guard pendingNotifySubs == 0 else { return }
        print("[GFP GATT] Subscribed to FE2C1234 Key-Based Pairing notifications")

        guard let antiSpoofKey else {
            stage = .done
            timer?.invalidate()
            manager.cancelPeripheralConnection(p)
            print("GFP_VERIFY PASS (0xFE2C adv + GATT Model ID + 0x2A26 FW Rev + KBP CCCD verified)")
            exit(0)
        }

        if providerAddrBE == nil {
            print("[GFP] Resolving headset BR/EDR MAC via IOBluetooth for KBP verification...")
            providerAddrBE = ClassicInquiryHelper(targetName: p.name ?? targetName).resolve(timeoutSeconds: 3.0)
        }
        guard let targetAddr = providerAddrBE else {
            fail("Could not auto-resolve Provider BR/EDR MAC via IOBluetooth (macOS CoreBluetooth redacts BLE RPAs); re-run with --provider-addr AA:BB:CC:DD:EE:FF")
        }
        print("[GFP KBP] Using Provider target address \(hexString(targetAddr, sep: ":"))")

        do {
            let derived = try deriveGfpsSession(antiSpoofPriv: antiSpoofKey)
            aesKey = derived.aesKey
            seekerPubXY64 = derived.seekerPubXY64

            var plain: [UInt8] = [0x00, 0x00] // Key-Based Pairing Request
            plain += targetAddr
            for i in 0..<8 { plain.append(UInt8.random(in: 0...255) ^ UInt8(i)) }
            let enc16 = try aes128ECB(encrypt: true, key: aesKey, block: plain)
            let pkt80 = Data(enc16 + seekerPubXY64)
            guard let kbpChar else { fail("Missing KBP characteristic") }
            stage = .awaitingKbpResponse
            p.writeValue(pkt80, for: kbpChar, type: .withResponse)
            armTimeout(15, "awaiting FE2C1234 Key-Based Pairing encrypted response")
        } catch {
            fail("ECDH/AES setup failed: \(error)")
        }
    }

    func peripheral(_ p: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic, error: Error?) {
        guard error == nil, let val = characteristic.value else {
            fail("Read/notify failed on \(characteristic.uuid): \(error?.localizedDescription ?? "nil value")")
        }
        let bytes = [UInt8](val)

        if stage == .readingModelAndFw {
            if characteristic.uuid == gfpModelCharUUID {
                guard bytes.count == 3, (bytes[0] | bytes[1] | bytes[2]) != 0 else {
                    fail("Invalid FE2C1233 Model ID length/value: 0x\(hexString(bytes))")
                }
                if let expectedModel, bytes != expectedModel {
                    fail("GATT FE2C1233 Model ID 0x\(hexString(bytes)) != expected 0x\(hexString(expectedModel))")
                }
                if advFe2cBytes.count == 3, bytes != advFe2cBytes {
                    fail("GATT FE2C1233 Model ID 0x\(hexString(bytes)) != advertised 0x\(hexString(advFe2cBytes))")
                }
                readModelBytes = bytes
                print("[GFP GATT] FE2C1233 Model ID = 0x\(hexString(bytes)) (OK)")
            } else if characteristic.uuid == fwRevCharUUID {
                let s = String(decoding: bytes, as: UTF8.self).trimmingCharacters(in: .controlCharacters)
                guard !s.isEmpty else { fail("Empty 0x2A26 Firmware Revision") }
                readFwStrings.append("\(characteristic.service?.uuid.uuidString ?? "?"): \"\(s)\"")
            }
            pendingReads -= 1
            if pendingReads == 0 {
                guard readModelBytes != nil, !readFwStrings.isEmpty else {
                    fail("Incomplete Model ID / Firmware Revision reads")
                }
                print("[GFP GATT] 0x2A26 Firmware Revision = \(readFwStrings.joined(separator: ", ")) (OK)")
                startNotificationsAndHandshake(p)
            }
            return
        }

        if stage == .awaitingKbpResponse && characteristic.uuid == gfpKbpCharUUID {
            guard bytes.count == 16 else {
                fail("Expected 16-byte FE2C1234 KBP notification, got \(bytes.count)B")
            }
            do {
                let dec = try aes128ECB(encrypt: false, key: aesKey, block: bytes)
                guard dec[0] == 0x01 else {
                    fail("Expected KBP response type 0x01, got 0x\(String(format: "%02x", dec[0]))")
                }
                let brEdrMac = Array(dec[1..<7])
                guard brEdrMac.contains(where: { $0 != 0 }) else {
                    fail("Provider returned all-zero BR/EDR MAC in KBP response")
                }
                print("[GFP KBP] Verified encrypted KBP response (0x01): Provider BR/EDR MAC = \(hexString(brEdrMac, sep: ":"))")

                var pkPlain: [UInt8] = [0x02] + testPasskeyBytes
                for _ in 0..<12 { pkPlain.append(UInt8.random(in: 0...255)) }
                let pkEnc = try aes128ECB(encrypt: true, key: aesKey, block: pkPlain)
                guard let passkeyChar else { fail("Missing FE2C1235 Passkey characteristic") }
                stage = .awaitingPasskeyResponse
                p.writeValue(Data(pkEnc), for: passkeyChar, type: .withResponse)
                armTimeout(15, "awaiting FE2C1235 Passkey encrypted response")
            } catch {
                fail("KBP decrypt failed: \(error)")
            }
            return
        }

        if stage == .awaitingPasskeyResponse && characteristic.uuid == gfpPasskeyUUID {
            guard bytes.count == 16 else {
                fail("Expected 16-byte FE2C1235 Passkey notification, got \(bytes.count)B")
            }
            do {
                let dec = try aes128ECB(encrypt: false, key: aesKey, block: bytes)
                guard dec[0] == 0x03, Array(dec[1..<4]) == testPasskeyBytes else {
                    fail("Passkey echo mismatch: got type=0x\(String(format: "%02x", dec[0])) pk=0x\(hexString(dec[1..<4]))")
                }
                print("[GFP PK] Verified encrypted Provider Passkey response (0x03, passkey=500000)")

                var acctPlain: [UInt8] = [0x04]
                for _ in 0..<15 { acctPlain.append(UInt8.random(in: 0...255)) }
                let acctEnc = try aes128ECB(encrypt: true, key: aesKey, block: acctPlain)
                guard let accountKeyChar else { fail("Missing FE2C1236 Account Key characteristic") }
                stage = .awaitingAccountKeyWrite
                p.writeValue(Data(acctEnc), for: accountKeyChar, type: .withResponse)
                armTimeout(15, "writing FE2C1236 Account Key")
            } catch {
                fail("Passkey decrypt/AccountKey encrypt failed: \(error)")
            }
        }
    }

    func peripheral(_ p: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        if let error {
            fail("GATT write failed on \(characteristic.uuid): \(error.localizedDescription)")
        }
        if stage == .awaitingAccountKeyWrite && characteristic.uuid == gfpAccountKeyUUID {
            print("[GFP AK] Provisioned encrypted 16-byte Account Key (0x04) on FE2C1236")
            stage = .done
            timer?.invalidate()
            manager.cancelPeripheralConnection(p)
            print("GFP_VERIFY PASS (full ECDH P-256 + AES-128 KBP + Passkey + Account Key verified)")
            exit(0)
        }
    }
}

private func runGfpCryptoSelfTest() throws {
    let priv = P256.KeyAgreement.PrivateKey()
    let b64 = priv.rawRepresentation.base64EncodedString()
    let parsed = try parseGfpPrivateKey(b64)
    let session = try deriveGfpsSession(antiSpoofPriv: parsed)
    guard session.aesKey.count == 16, session.seekerPubXY64.count == 64 else {
        throw ToolError.invalid("Invalid derived GFPS session lengths")
    }
    let plain: [UInt8] = [0x00, 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 1, 2, 3, 4, 5, 6, 7, 8]
    let enc = try aes128ECB(encrypt: true, key: session.aesKey, block: plain)
    let dec = try aes128ECB(encrypt: false, key: session.aesKey, block: enc)
    guard dec == plain else { throw ToolError.invalid("AES-128-ECB round-trip mismatch") }
    print("GFP_CRYPTO_SELFTEST PASS")
}

private func run() throws {
    var upload = false
    var verifyOnly = false
    var smartAncCheck = false
    var gfpVerify = false
    var gfpSelfTest = false
    var gfpModelStr: String?
    var gfpKeyStr: String?
    var gfpProviderAddrStr: String?
    var targetName = "Phon-S40"
    var expectedChipKey: UInt16 = 0x3496
    var imagePath: String?
    var keyPath = "build-br50/phon_ota_trusted_key.h"
    var args = Array(CommandLine.arguments.dropFirst()).makeIterator()
    while let arg = args.next() {
        switch arg {
        case "--upload": upload = true
        case "--verify": verifyOnly = true
        case "--smart-anc-check": smartAncCheck = true
        case "--gfp-verify": gfpVerify = true
        case "--gfp-self-test": gfpSelfTest = true
        case "--model":
            guard let value = args.next() else { throw ToolError.invalid("Missing --model <6-HEX>") }
            gfpModelStr = value
        case "--fp-key":
            guard let value = args.next() else { throw ToolError.invalid("Missing --fp-key <BASE64|64-HEX>") }
            gfpKeyStr = value
        case "--provider-addr":
            guard let value = args.next() else { throw ToolError.invalid("Missing --provider-addr <MAC>") }
            gfpProviderAddrStr = value
        case "--name":
            guard let value = args.next() else { throw ToolError.invalid("Missing --name <BT_NAME>") }
            targetName = value
        case "--chip-key":
            guard let value = args.next() else { throw ToolError.invalid("Missing --chip-key <HEX>") }
            let clean = value.hasPrefix("0x") || value.hasPrefix("0X") ? String(value.dropFirst(2)) : value
            guard let parsed = UInt16(clean, radix: 16) else { throw ToolError.invalid("Invalid --chip-key: \(value)") }
            expectedChipKey = parsed
        case "--public-key":
            guard let value = args.next() else { throw ToolError.invalid("Missing public key header path") }
            keyPath = value
        case "--help":
            print("Usage: ble_ota [--verify | --upload | --smart-anc-check | --gfp-verify [--model HEX] [--fp-key KEY] [--provider-addr MAC] [--name BT_NAME]] [--chip-key HEX] [--public-key HEADER] [IMAGE.phonota]")
            return
        default:
            guard !arg.hasPrefix("-"), imagePath == nil else { throw ToolError.invalid("Unexpected argument: \(arg)") }
            imagePath = arg
        }
    }
    if gfpSelfTest {
        try runGfpCryptoSelfTest()
        return
    }
    if gfpVerify {
        guard !upload, !verifyOnly, !smartAncCheck else {
            throw ToolError.invalid("Cannot combine --gfp-verify with OTA or --smart-anc-check flags")
        }
        let expectedModel = try gfpModelStr.map(parseGfpModelId)
        let antiSpoofKey = try gfpKeyStr.map(parseGfpPrivateKey)
        let providerAddr = try gfpProviderAddrStr.map(parseProviderMac)
        let verifier = GfpVerifier(expectedModel: expectedModel,
                                   antiSpoofKey: antiSpoofKey,
                                   providerAddrBE: providerAddr,
                                   targetName: targetName)
        withExtendedLifetime(verifier) { RunLoop.main.run() }
        return
    }
    if smartAncCheck {
        guard !upload, !verifyOnly else {
            throw ToolError.invalid("Cannot combine --smart-anc-check with --upload or --verify")
        }
        let uploader = Uploader(image: nil, upload: false, smartAncCheck: true)
        withExtendedLifetime(uploader) { RunLoop.main.run() }
        return
    }
    guard !(upload && verifyOnly), let imagePath else {
        throw ToolError.invalid("Usage: ble_ota [--verify | --upload | --smart-anc-check | --gfp-verify] [--chip-key HEX] [--public-key HEADER] [IMAGE.phonota]")
    }
    let image = try Image(path: imagePath, publicHeader: keyPath, expectedChipKey: expectedChipKey)
    if verifyOnly { return }
    let uploader = Uploader(image: image, upload: upload)
    withExtendedLifetime(uploader) { RunLoop.main.run() }
}

do {
    try run()
} catch {
    fputs("Error: \(error)\n", stderr)
    exit(1)
}
