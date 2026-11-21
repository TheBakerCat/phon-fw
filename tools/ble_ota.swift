#!/usr/bin/env swift
import CoreBluetooth
import CryptoKit
import Foundation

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

    init(path: String, publicHeader: String) throws {
        let bytes = [UInt8](try Data(contentsOf: URL(fileURLWithPath: path)))
        guard bytes.count > 128, Array(bytes[0..<8]) == [0x53, 0x34, 0x30, 0x4f, 0x54, 0x41, 0x01, 0x00],
              Array(bytes[8..<16]) == [0x4e, 0x38, 0x30, 0x37, 0x4c, 0x4a, 0, 0] else {
            throw ToolError.invalid("Invalid S40OTA magic or hardware ID")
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
        guard chipKey == 0x3496 else {
            throw ToolError.invalid("Unexpected flash cipher key")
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

private let serviceUUID = CBUUID(string: "4855594C-4F53-3430-0001-000000000000")
private let commandUUID = CBUUID(string: "4855594C-4F53-3430-0002-000000000000")

private func frame(sequence: UInt8, opcode: UInt8, payload: [UInt8]) -> Data {
    var result: [UInt8] = [0x53, 0x34, 1, sequence, opcode]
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
                print("Found connected OpenFW service UUID, connectability already connected")
                connect(connected)
            } else {
                print("Searching for OpenFW service UUID")
                central.scanForPeripherals(withServices: nil)
                armTimeout(seconds: 30, stage: "searching for S40 OpenFW")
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
        print("Matched OpenFW service UUID, connectability \(connectable == true ? "yes" : "unknown")")
        connect(peripheral)
    }

    private func connect(_ peripheral: CBPeripheral) {
        device = peripheral
        manager.stopScan()
        peripheral.delegate = self
        manager.connect(peripheral)
        armTimeout(seconds: 30, stage: "connecting to S40 OpenFW")
    }

    func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        peripheral.discoverServices([serviceUUID])
        armTimeout(seconds: 30, stage: "discovering the OpenFW service")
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
            fail("OpenFW service unavailable")
        }
        peripheral.discoverCharacteristics([commandUUID], for: service)
        armTimeout(seconds: 30, stage: "discovering the command characteristic")
    }

    func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard error == nil, let cmd = service.characteristics?.first(where: { $0.uuid == commandUUID }),
              cmd.properties.contains(.write), cmd.properties.contains(.notify) else {
            fail("OpenFW command characteristic unavailable")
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
        guard bytes.count >= 10, bytes[0] == 0x53, bytes[1] == 0x34, bytes[2] == 1,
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

private func run() throws {
    var upload = false
    var verifyOnly = false
    var smartAncCheck = false
    var imagePath: String?
    var keyPath = "build-br50/s40_ota_trusted_key.h"
    var args = Array(CommandLine.arguments.dropFirst()).makeIterator()
    while let arg = args.next() {
        switch arg {
        case "--upload": upload = true
        case "--verify": verifyOnly = true
        case "--smart-anc-check": smartAncCheck = true
        case "--public-key":
            guard let value = args.next() else { throw ToolError.invalid("Missing public key header path") }
            keyPath = value
        case "--help":
            print("Usage: ble_ota [--verify | --upload | --smart-anc-check] [--public-key HEADER] [IMAGE.s40ota]")
            return
        default:
            guard !arg.hasPrefix("-"), imagePath == nil else { throw ToolError.invalid("Unexpected argument") }
            imagePath = arg
        }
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
        throw ToolError.invalid("Usage: ble_ota [--verify | --upload | --smart-anc-check] [--public-key HEADER] [IMAGE.s40ota]")
    }
    let image = try Image(path: imagePath, publicHeader: keyPath)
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
