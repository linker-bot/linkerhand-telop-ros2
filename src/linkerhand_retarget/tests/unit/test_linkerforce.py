import pytest
import array
import math
import struct
import threading
from datetime import datetime
from pathlib import Path
from linkerhand_retarget.linkerhand.constants import HandType
from linkerhand_retarget.linkerhand import linkerforce as linkerforce_module
from linkerhand_retarget.linkerhand.linkerforce import (
    CircularBuffer,
    CommandCode,
    ForceSerialReader,
    FrameHandler,
    FrameParser,
    FrameParseState,
    SerialConnection,
    BUFFER_SIZE,
    FRAME_HEADER,
    LINKERFORCE_ABNORMAL_LOG_FILE_PATH,
    PINKY_JUMP_LOG_FILE_PATH,
    resolve_position_query_command_for_version,
    VERSION_QUERY_RETRY_COUNT,
)


class TestCircularBuffer:
    def test_initialization(self):
        buf = CircularBuffer()
        assert buf.data_len == 0
        assert buf.read_pos == 0
        assert buf.write_pos == 0

    def test_write_single_byte(self):
        buf = CircularBuffer()
        buf.write([0x5D])
        assert buf.data_len == 1
        assert buf.read_pos == 0
        assert buf.write_pos == 1

    def test_read_byte(self):
        buf = CircularBuffer()
        buf.write([0x5D, 0x01])
        byte = buf.read_byte()
        assert byte == 0x5D
        assert buf.data_len == 1

    def test_read_empty_buffer(self):
        buf = CircularBuffer()
        byte = buf.read_byte()
        assert byte is None

    def test_write_multiple_bytes(self):
        buf = CircularBuffer()
        data = [0x01, 0x02, 0x03, 0x04, 0x05]
        buf.write(data)
        assert buf.data_len == 5

    def test_read_write_sequence(self):
        buf = CircularBuffer()
        buf.write([10, 20, 30])
        assert buf.read_byte() == 10
        assert buf.read_byte() == 20
        assert buf.read_byte() == 30
        assert buf.read_byte() is None

    def test_buffer_wrap_around(self):
        buf = CircularBuffer()
        for i in range(BUFFER_SIZE + 10):
            buf.write([i % 256])
        assert buf.data_len == BUFFER_SIZE


class TestFrameParser:
    def test_initialization(self):
        parser = FrameParser()
        assert parser.state == FrameParseState.HEADER
        assert parser.expected_len == 0
        assert parser.current_pos == 0

    def test_reset(self):
        parser = FrameParser()
        parser.state = FrameParseState.DATA
        parser.current_pos = 5
        parser.reset()
        assert parser.state == FrameParseState.HEADER
        assert parser.current_pos == 0

    def test_process_byte_finds_header(self):
        parser = FrameParser()
        result = parser.process_byte(FRAME_HEADER)
        assert parser.state == FrameParseState.CMD

    def test_process_byte_accumulates_data(self):
        parser = FrameParser()
        parser.process_byte(FRAME_HEADER)
        parser.process_byte(0x01)
        parser.process_byte(0x03)
        for i in range(3):
            parser.process_byte(i)
        parser.process_byte(0)

    def test_state_transitions(self):
        parser = FrameParser()
        assert parser.state == FrameParseState.HEADER
        
        parser.process_byte(FRAME_HEADER)
        assert parser.state == FrameParseState.CMD
        
        parser.process_byte(0x01)
        assert parser.state == FrameParseState.LENGTH
        
        parser.process_byte(0x02)
        assert parser.state == FrameParseState.DATA

    def test_process_multiple_frames(self):
        parser = FrameParser()
        frame1 = [FRAME_HEADER, 0x01, 0x02, 0xAA, 0xBB]
        for byte in frame1:
            parser.process_byte(byte)
        
        parser.reset()
        frame2 = [FRAME_HEADER, 0x02, 0x01, 0xCC]
        for byte in frame2:
            parser.process_byte(byte)

    def test_invalid_command_candidate_resyncs_to_next_valid_frame_header(self):
        parser = FrameParser()
        valid_frame = FrameHandler.pack_data(
            CommandCode.POSITION_QUERY.value,
            struct.pack("<21f", *range(21)),
        )
        stream = bytes([FRAME_HEADER, 0x66, 0x43, 0x26, 0x83, 0x71, 0x43]) + valid_frame

        parsed_commands = []
        for byte in stream:
            if parser.process_byte(byte):
                parsed_commands.append(parser.frame_buf[1])
                parser.reset()

        assert parsed_commands == [CommandCode.POSITION_QUERY.value]


class TestFrameHandlerPositionFrames:
    @staticmethod
    def _position_payload(degrees):
        return array.array("B", struct.pack("<21f", *degrees))

    @staticmethod
    def _position_frame(degrees):
        payload = struct.pack("<21f", *degrees)
        return array.array(
            "B",
            FrameHandler.pack_data(CommandCode.POSITION_QUERY.value, payload),
        )

    @staticmethod
    def _compressed_position_frame(hundredth_degrees):
        payload = struct.pack("<21H", *hundredth_degrees)
        return array.array(
            "B",
            FrameHandler.pack_data(
                CommandCode.COMPRESSED_POSITION_QUERY.value,
                payload,
            ),
        )

    def test_compressed_position_frame_decodes_little_endian_uint16_hundredths(
        self,
    ):
        handler = FrameHandler(HandType.right)
        raw_values = [0] * 21
        raw_values[4] = 12345
        raw_values[20] = 36000
        frame = self._compressed_position_frame(raw_values)

        result = handler.handle_frame(frame)

        assert result == {"poslist": handler.poslist}
        assert handler.poslist[4] == pytest.approx(math.radians(123.45))
        assert handler.poslist[20] == pytest.approx(math.radians(360.0))

    def test_position_frame_rejects_non_21_channel_payload_without_overwriting_poslist(self):
        handler = FrameHandler(HandType.right)
        previous = [42.0] * 21
        handler.poslist = previous
        payload = array.array("B", struct.pack("<20f", *range(20)))

        result = handler._handle_position(payload)

        assert result is None
        assert handler.poslist == previous

    def test_position_frame_rejects_non_finite_values_without_overwriting_poslist(self):
        handler = FrameHandler(HandType.right)
        previous = [42.0] * 21
        handler.poslist = previous
        values = [0.0] * 20 + [math.nan]
        payload = array.array("B", struct.pack("<21f", *values))

        result = handler._handle_position(payload)

        assert result is None
        assert handler.poslist == previous

    def test_position_frame_rejects_any_degree_over_360_without_overwriting_poslist(self, monkeypatch, tmp_path):
        log_file = tmp_path / "linkerforce_abnormal.log"
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_ABNORMAL_LOG_FILE_PATH",
            log_file,
        )
        handler = FrameHandler(HandType.right)
        previous = [42.0] * 21
        handler.poslist = previous
        values = [0.0] * 20 + [361.0]
        frame = self._position_frame(values)

        result = handler.handle_frame(frame)

        assert result is None
        assert handler.poslist == previous
        log_text = log_file.read_text(encoding="utf-8")
        assert "[LinkerForce位置错报文]" in log_text
        assert "idx=20" in log_text
        assert "degree=361.000000" in log_text
        assert f"frame={' '.join(f'{byte:02X}' for byte in frame)}" in log_text

    def test_position_frame_rejects_any_negative_degree_without_overwriting_poslist(self, monkeypatch, tmp_path):
        log_file = tmp_path / "linkerforce_abnormal.log"
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_ABNORMAL_LOG_FILE_PATH",
            log_file,
        )
        handler = FrameHandler(HandType.right)
        previous = [42.0] * 21
        handler.poslist = previous
        values = [0.0] * 21
        values[7] = -1.0
        frame = self._position_frame(values)

        result = handler.handle_frame(frame)

        assert result is None
        assert handler.poslist == previous
        log_text = log_file.read_text(encoding="utf-8")
        assert "[LinkerForce位置错报文]" in log_text
        assert "idx=7" in log_text
        assert "degree=-1.000000" in log_text
        assert f"frame={' '.join(f'{byte:02X}' for byte in frame)}" in log_text

    def test_a6_position_frame_rejects_non_21_channel_payload_without_overwriting_poslist(self):
        handler = FrameHandler(HandType.right)
        previous = [42.0] * 21
        handler.poslist = previous
        payload = array.array("B", struct.pack("<5h", *range(5)))

        result = handler._handle_a6_position(payload)

        assert result is None
        assert handler.poslist == previous

    def test_a6_position_frame_accepts_21_channel_payload(self):
        handler = FrameHandler(HandType.right)
        values = list(range(21))
        payload = array.array("B", struct.pack("<21h", *values))

        result = handler._handle_a6_position(payload)

        assert result == {"poslist": handler.poslist, "force_response": True}
        assert len(handler.poslist) == 21

    def test_right_pinky_end_jump_does_not_log_raw_radian_threshold_noise(self, monkeypatch, tmp_path):
        messages = []
        log_file = tmp_path / "linkerforce_abnormal.log"
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_ABNORMAL_LOG_FILE_PATH",
            log_file,
        )

        class FakeLogger:
            def log(self, level, message):
                messages.append((level, message))

        handler = FrameHandler(HandType.right, logger=FakeLogger())
        first = [0.0] * 21
        second = first.copy()
        second[20] = 30.0

        assert handler._handle_position(self._position_payload(first)) is not None
        assert messages == []

        assert handler._handle_position(self._position_payload(second)) is not None

        assert messages == []
        assert not log_file.exists()

    def test_position_packet_logging_is_disabled_by_default(self, monkeypatch, tmp_path):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_PACKET_LOG_DIR",
            tmp_path,
        )
        handler = FrameHandler(HandType.right)
        frame = self._position_frame([0.0] * 21)

        result = handler.handle_frame(frame)

        assert result == {"poslist": handler.poslist}
        assert list(tmp_path.rglob("*")) == []

    def test_position_packet_logging_records_context_by_hand_and_hour(self, monkeypatch, tmp_path):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_PACKET_LOG_DIR",
            tmp_path,
        )

        class FakeDateTime:
            @staticmethod
            def now():
                return datetime(2026, 8, 17, 14, 23, 45, 123456)

        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.datetime",
            FakeDateTime,
        )
        degrees = [0.0] * 20 + [90.0]
        frame = self._position_frame(degrees)
        left_handler = FrameHandler(HandType.left, log_position_packets=True)
        right_handler = FrameHandler(HandType.right, log_position_packets=True)

        left_result = left_handler.handle_frame(frame)
        right_result = right_handler.handle_frame(frame)

        assert left_result == {"poslist": left_handler.poslist}
        assert right_result == {"poslist": right_handler.poslist}
        left_log = tmp_path / "left" / "2026-08-17" / "14.log"
        right_log = tmp_path / "right" / "2026-08-17" / "14.log"
        assert left_log.exists()
        assert right_log.exists()
        assert not (tmp_path / "linkerforce_packet.log").exists()

        left_log_text = left_log.read_text(encoding="utf-8")
        right_log_text = right_log.read_text(encoding="utf-8")
        assert "[LinkerForce位置报文]" in left_log_text
        assert "timestamp=2026-08-17T14:23:45.123456" in left_log_text
        assert "handtype=left" in left_log_text
        assert "handtype=right" not in left_log_text
        assert f"frame={' '.join(f'{byte:02X}' for byte in frame)}" in left_log_text
        assert "parsed=[" in left_log_text
        assert "1.570796" in left_log_text
        assert "handtype=right" in right_log_text
        assert "handtype=left" not in right_log_text

    def test_default_abnormal_log_path_is_under_linkerforce_tmp(self):
        assert isinstance(LINKERFORCE_ABNORMAL_LOG_FILE_PATH, Path)
        assert LINKERFORCE_ABNORMAL_LOG_FILE_PATH.name == "linkerforce_abnormal.log"
        assert LINKERFORCE_ABNORMAL_LOG_FILE_PATH.parent.name == "tmp"
        assert PINKY_JUMP_LOG_FILE_PATH == LINKERFORCE_ABNORMAL_LOG_FILE_PATH

    def test_default_packet_log_dir_is_under_linkerforce_log(self):
        packet_log_dir = linkerforce_module.LINKERFORCE_PACKET_LOG_DIR
        assert isinstance(packet_log_dir, Path)
        assert packet_log_dir.name == "linkerforce_packet"
        assert packet_log_dir.parent.name == "log"

    def test_left_pinky_end_jump_does_not_log_right_hand_trace(self):
        messages = []

        class FakeLogger:
            def log(self, level, message):
                messages.append((level, message))

        handler = FrameHandler(HandType.left, logger=FakeLogger())
        first = [0.0] * 21
        second = first.copy()
        second[20] = 30.0

        handler._handle_position(self._position_payload(first))
        handler._handle_position(self._position_payload(second))

        assert messages == []

    def test_unknown_command_logs_raw_frame_context(self, monkeypatch, tmp_path):
        messages = []
        log_file = tmp_path / "linkerforce_abnormal.log"
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.LINKERFORCE_ABNORMAL_LOG_FILE_PATH",
            log_file,
        )

        class FakeLogger:
            def log(self, level, message):
                messages.append((level, message))

        handler = FrameHandler(HandType.right, logger=FakeLogger())
        frame = array.array("B", FrameHandler.pack_data(0x66, b"\x01\x02"))

        result = handler.handle_frame(frame)

        assert result is None
        assert messages == []
        log_text = log_file.read_text(encoding="utf-8")
        assert "[LinkerForce异常帧]" in log_text
        assert "Unknown command: 0x66" in log_text
        assert "frame=5D 66 02 01 02 C8" in log_text

    def test_product_version_frame_decodes_ascii_payload_as_is(self):
        handler = FrameHandler(HandType.right)
        product_payload = b"LinkerForce-O30\r\n"
        frame = array.array(
            "B",
            FrameHandler.pack_data(
                CommandCode.PRODUCT_VERSION_QUERY.value,
                product_payload,
            ),
        )

        assert handler.handle_frame(frame) == {
            "product_version": product_payload.decode("ascii"),
        }


class TestConstants:
    def test_buffer_size(self):
        assert BUFFER_SIZE == 1024

    def test_frame_header(self):
        assert FRAME_HEADER == 0x5D

    def test_frame_parse_states(self):
        assert FrameParseState.HEADER.value == 0
        assert FrameParseState.CMD.value == 1
        assert FrameParseState.LENGTH.value == 2
        assert FrameParseState.DATA.value == 3
        assert FrameParseState.CHECKSUM.value == 4


class TestForceSerialReaderVersionQuery:
    def test_product_version_query_command_is_empty_payload(self):
        reader = ForceSerialReader(HandType.right)

        assert reader.pack_09_data() == FrameHandler.pack_data(
            CommandCode.PRODUCT_VERSION_QUERY.value,
        )

    @pytest.mark.parametrize(
        "firmware, expected_version, query_product",
        [
            (20105, "2.1.5", False),
            (30102, "3.1.2", False),
            (30103, "3.1.3", True),
            (30104, "3.1.4", True),
            (30201, "3.2.1", True),
            (30909, "3.9.9", True),
            (30910, "3.9.10", False),
            (31000, "3.10.0", False),
            (40000, "4.0.0", False),
        ],
    )
    def test_product_version_query_firmware_bounds(
        self, monkeypatch, firmware, expected_version, query_product
    ):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        firmware_payload = struct.pack("<IB", firmware, 1)
        firmware_frame = FrameHandler.pack_data(
            CommandCode.VERSION_QUERY.value,
            firmware_payload,
        )
        product_frame = FrameHandler.pack_data(
            CommandCode.PRODUCT_VERSION_QUERY.value,
            b"LinkerForce-O30",
        )

        class FakeSerialPort:
            def __init__(self):
                self.writes = []
                self.buffer = bytearray()

            @property
            def in_waiting(self):
                return len(self.buffer)

            def write(self, data):
                self.writes.append(bytes(data))
                if data == FrameHandler.pack_data(CommandCode.VERSION_QUERY.value):
                    self.buffer.extend(firmware_frame)
                elif data == FrameHandler.pack_data(CommandCode.PRODUCT_VERSION_QUERY.value):
                    self.buffer.extend(product_frame)

            def read(self, size):
                data = bytes(self.buffer[:size])
                del self.buffer[:size]
                return data

            def reset_input_buffer(self):
                self.buffer.clear()

            def reset_output_buffer(self):
                pass

        reader = ForceSerialReader(HandType.right)
        serial_port = FakeSerialPort()
        reader.serial_port = serial_port

        assert reader.query_version_sync(response_wait=0) is True
        assert reader.version == expected_version
        assert reader.product_version == ("LinkerForce-O30" if query_product else None)
        expected_writes = [reader.pack_01_data()]
        if query_product:
            expected_writes.append(reader.pack_09_data())
        assert serial_port.writes == expected_writes

    def test_position_packet_logging_flag_is_passed_to_frame_handler(self):
        reader = ForceSerialReader(HandType.right, log_position_packets=True)

        assert reader._handler.log_position_packets is True

    def test_position_query_defaults_to_legacy_0x03(self):
        reader = ForceSerialReader(HandType.right)
        reader.handtype = "Right"

        assert reader._get_query_data() == FrameHandler.pack_data(
            CommandCode.POSITION_QUERY.value,
        )

    @pytest.mark.parametrize(
        "version, expected_command, expected_message",
        [
            ("2.1.5", CommandCode.COMPRESSED_POSITION_QUERY.value, "主动查询切换为 0x05"),
            ("2.1.4", CommandCode.POSITION_QUERY.value, "主动查询使用 0x03"),
            ("unknown", CommandCode.POSITION_QUERY.value, "未能识别 LinkerForce 版本 unknown"),
        ],
    )
    def test_version_switches_position_query_mode_and_logs_hint(
        self,
        version,
        expected_command,
        expected_message,
    ):
        messages = []

        reader = ForceSerialReader(
            HandType.right,
            logger=lambda level, message: messages.append((level, message)),
        )
        reader.version = version

        assert reader.position_query_command == expected_command
        assert any(expected_message in message for _level, message in messages)
        assert resolve_position_query_command_for_version(version) == expected_command

    def test_query_version_sync_can_suppress_version_hint_logs(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        messages = []

        class FakeSerialPort:
            def __init__(self):
                payload = struct.pack("<IB", 20105, 1)
                self.buffer = bytearray(FrameHandler.pack_data(CommandCode.VERSION_QUERY.value, payload))
                self.is_open = True

            @property
            def in_waiting(self):
                return len(self.buffer)

            def write(self, _data):
                pass

            def read(self, size):
                data = bytes(self.buffer[:size])
                del self.buffer[:size]
                return data

            def reset_input_buffer(self):
                pass

            def reset_output_buffer(self):
                pass

        reader = ForceSerialReader(
            HandType.right,
            logger=lambda level, message: messages.append((level, message)),
        )
        reader.serial_port = FakeSerialPort()

        assert reader.query_version_sync(response_wait=0, log_version_hint=False) is True
        assert reader.version == "2.1.5"
        assert reader.position_query_command == CommandCode.COMPRESSED_POSITION_QUERY.value
        assert messages == []

    def test_compressed_position_query_mode_gets_selected_after_version_detection(self):
        reader = ForceSerialReader(HandType.right)
        reader.handtype = "Right"
        reader.version = "2.1.5"

        assert reader._get_query_data() == FrameHandler.pack_data(
            CommandCode.COMPRESSED_POSITION_QUERY.value,
        )

    def test_sync_version_query_retries_until_retry_limit_without_thread(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        payload = struct.pack("<IB", 10203, 1)
        version_frame = FrameHandler.pack_data(CommandCode.VERSION_QUERY.value, payload)

        class FakeSerialPort:
            def __init__(self):
                self.write_count = 0
                self.buffer = bytearray()
                self.is_open = True

            @property
            def in_waiting(self):
                return len(self.buffer)

            def write(self, _data):
                self.write_count += 1
                if self.write_count == VERSION_QUERY_RETRY_COUNT:
                    self.buffer.extend(version_frame)

            def read(self, size):
                data = bytes(self.buffer[:size])
                del self.buffer[:size]
                return data

            def reset_input_buffer(self):
                self.buffer.clear()

            def reset_output_buffer(self):
                pass

        reader = ForceSerialReader(HandType.right)
        serial_port = FakeSerialPort()
        reader.serial_port = serial_port

        assert reader.query_version_sync(response_wait=0) is True
        assert serial_port.write_count == VERSION_QUERY_RETRY_COUNT
        assert reader.handtype == "Right"
        assert reader.version == "1.2.3"


class TestSerialConnectionClose:
    def test_open_requests_exclusive_serial_access(self, monkeypatch):
        serial_kwargs = {}

        class FakeSerialPort:
            def __init__(self, **kwargs):
                serial_kwargs.update(kwargs)

        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.serial.Serial",
            lambda **kwargs: FakeSerialPort(**kwargs),
        )

        connection = SerialConnection()

        assert connection.open("/dev/ttyUSB0", 2000000) is True
        assert serial_kwargs["port"] == "/dev/ttyUSB0"
        assert serial_kwargs["baudrate"] == 2000000
        assert serial_kwargs["exclusive"] is True

    def test_close_cancels_pending_read_before_closing_port(self):
        events = []

        class FakeSerialPort:
            is_open = True

            def cancel_read(self):
                events.append("cancel_read")

            def close(self):
                events.append("close")
                self.is_open = False

        connection = SerialConnection()
        connection.serial_port = FakeSerialPort()

        connection.close()

        assert events == ["cancel_read", "close"]
        assert connection.serial_port is None
        assert not connection.running.is_set()

    def test_run_exits_without_logging_error_after_stop(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        messages = []

        class FakeLogger:
            def log(self, level, message):
                messages.append((level, message))

        class ClosedPort:
            @property
            def in_waiting(self):
                raise OSError("port closed")

        connection = SerialConnection(logger=FakeLogger(), isdebug=True)
        connection.serial_port = ClosedPort()
        connection.running.set()
        connection.running.clear()

        connection._run(None, None)

        assert messages == []

    def test_run_stops_without_read_error_log_on_bad_file_descriptor(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        messages = []

        class FakeLogger:
            def log(self, level, message):
                messages.append((level, message))

        class BadFileDescriptorPort:
            @property
            def in_waiting(self):
                raise OSError(9, "Bad file descriptor")

        connection = SerialConnection(logger=FakeLogger(), isdebug=True)
        connection.serial_port = BadFileDescriptorPort()
        connection.running.set()

        thread = threading.Thread(target=connection._run, args=(None, None), daemon=True)
        thread.start()
        thread.join(timeout=0.2)
        was_alive = thread.is_alive()
        connection.running.clear()
        thread.join(timeout=0.2)

        assert not was_alive
        assert messages == []

    def test_run_writes_query_data_through_configured_writer(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.QUERY_INTERVAL",
            0,
        )
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        events = []
        connection = SerialConnection()

        class FakeSerialPort:
            @property
            def in_waiting(self):
                return 0

            def write(self, data):
                events.append(("direct", data))
                connection.running.clear()

        def locked_writer(data):
            events.append(("locked", data))
            connection.running.clear()
            return True

        connection.serial_port = FakeSerialPort()
        connection.running.set()
        connection._write_callback = locked_writer

        connection._run(None, lambda: b"query")

        assert events == [("locked", b"query")]


class TestForceSerialReaderWrites:
    def test_query_serial_port_requests_exclusive_serial_access(self, monkeypatch):
        serial_kwargs = {}

        class FakeSerialPort:
            is_open = True

            def __init__(self, port, baudrate, **kwargs):
                serial_kwargs.update({"port": port, "baudrate": baudrate, **kwargs})

            def reset_input_buffer(self):
                pass

            def reset_output_buffer(self):
                pass

            def write(self, _data):
                pass

            @property
            def in_waiting(self):
                return 0

            def close(self):
                self.is_open = False

        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.serial.Serial",
            lambda port, baudrate, **kwargs: FakeSerialPort(port, baudrate, **kwargs),
        )
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        reader = ForceSerialReader(HandType.right)
        reader.baudrates = [2000000]

        assert reader.query_serial_port("/dev/ttyUSB0", timeout=0)[0] is False
        assert serial_kwargs["port"] == "/dev/ttyUSB0"
        assert serial_kwargs["baudrate"] == 2000000
        assert serial_kwargs["exclusive"] is True

    def test_force_feedback_write_uses_reader_write_lock(self):
        events = []

        class TrackingLock:
            def __enter__(self):
                events.append("lock_enter")

            def __exit__(self, _exc_type, _exc, _traceback):
                events.append("lock_exit")
                return False

        class FakeSerialPort:
            def write(self, data):
                events.append(("write", data))

        reader = ForceSerialReader(HandType.right)
        reader.serial_port = FakeSerialPort()
        reader._serial_write_lock = TrackingLock()
        reader.pack_04_data = lambda: b"force"

        assert reader.write_force_feedback() is True
        assert events == ["lock_enter", ("write", b"force"), "lock_exit"]

    def test_write_packet_uses_reader_write_lock(self):
        events = []

        class TrackingLock:
            def __enter__(self):
                events.append("lock_enter")

            def __exit__(self, _exc_type, _exc, _traceback):
                events.append("lock_exit")
                return False

        class FakeSerialPort:
            def write(self, data):
                events.append(("write", data))

        reader = ForceSerialReader(HandType.right)
        reader.serial_port = FakeSerialPort()
        reader._serial_write_lock = TrackingLock()

        assert reader.write_packet(b"version") is True
        assert events == ["lock_enter", ("write", b"version"), "lock_exit"]

    def test_sync_version_query_stops_after_first_success(self, monkeypatch):
        monkeypatch.setattr(
            "linkerhand_retarget.linkerhand.linkerforce.time.sleep",
            lambda _seconds: None,
        )

        payload = struct.pack("<IB", 10203, 1)
        version_frame = FrameHandler.pack_data(CommandCode.VERSION_QUERY.value, payload)

        class FakeSerialPort:
            def __init__(self):
                self.write_count = 0
                self.buffer = bytearray(version_frame)
                self.is_open = True

            @property
            def in_waiting(self):
                return len(self.buffer)

            def write(self, _data):
                self.write_count += 1

            def read(self, size):
                data = bytes(self.buffer[:size])
                del self.buffer[:size]
                return data

            def reset_input_buffer(self):
                pass

            def reset_output_buffer(self):
                pass

        reader = ForceSerialReader(HandType.right)
        serial_port = FakeSerialPort()
        reader.serial_port = serial_port

        assert reader.query_version_sync(response_wait=0) is True
        assert serial_port.write_count == 1
        assert reader.handtype == "Right"
        assert reader.version == "1.2.3"


class TestForceSerialReaderPositionSnapshot:
    @staticmethod
    def position_frame(degrees=90.0):
        return array.array("B", FrameHandler.pack_data(
            CommandCode.POSITION_QUERY.value, struct.pack("<21f", *([degrees] * 21))))

    def test_initial_snapshot_ignores_legacy_position_assignment(self):
        reader = ForceSerialReader(HandType.right)
        reader.poslist = [1.0] * 21
        assert reader.get_position_snapshot() == (0, 0, None, [0.0] * 21)
        assert reader.position_frame_count == 0
        assert reader.poslist == [1.0] * 21

    @pytest.mark.parametrize("command,payload", [
        (CommandCode.POSITION_QUERY, struct.pack("<21f", *([90.0] * 21))),
        (CommandCode.COMPRESSED_POSITION_QUERY, struct.pack("<21H", *([9000] * 21))),
        (CommandCode.A3_POSITION, struct.pack("<21f", *([90.0] * 21))),
        (CommandCode.A6_POSITION, struct.pack("<21h", *([9000] * 21))),
    ])
    def test_valid_positions_update_atomic_copied_snapshot(self, monkeypatch, command, payload):
        reader = ForceSerialReader(HandType.right)
        monkeypatch.setattr(linkerforce_module.time, "monotonic", lambda: 12.5)
        reader._on_data_received(array.array("B", FrameHandler.pack_data(command.value, payload)))
        session, sequence, received_at, positions = reader.get_position_snapshot()
        assert session == 0
        assert sequence == 1
        assert received_at == 12.5
        assert positions == pytest.approx([math.pi / 2] * 21)
        positions[0] = -1
        reader.poslist = [2.0] * 21
        assert reader.get_position_snapshot()[3] == pytest.approx([math.pi / 2] * 21)
        monkeypatch.setattr(linkerforce_module.time, "monotonic", lambda: 13.0)
        reader._on_data_received(self.position_frame(180.0))
        assert reader.get_position_snapshot() == (0, 2, 13.0, reader.poslist)
        assert reader.position_frame_count == 2

    @pytest.mark.parametrize("command,payload", [
        (CommandCode.VERSION_QUERY, struct.pack("<IB", 20105, 1)),
        (CommandCode.PRODUCT_VERSION_QUERY, b"LinkerForce-O30"),
        (CommandCode.FORCE_FEEDBACK, struct.pack(">5h", *range(5))),
        (CommandCode.POSITION_QUERY, struct.pack("<20f", *([90.0] * 20))),
        (CommandCode.POSITION_QUERY, struct.pack("<21f", *([float("nan")] * 21))),
        (CommandCode.COMPRESSED_POSITION_QUERY, struct.pack("<20H", *([9000] * 20))),
    ])
    def test_non_position_and_invalid_frames_preserve_snapshot(self, monkeypatch, command, payload):
        reader = ForceSerialReader(HandType.right)
        reader._on_data_received(self.position_frame())
        before = reader.get_position_snapshot()
        monkeypatch.setattr(linkerforce_module.time, "monotonic", lambda: 99.0)
        reader._on_data_received(array.array("B", FrameHandler.pack_data(command.value, payload)))
        assert reader.get_position_snapshot() == before
        assert reader.position_frame_count == 1

    @pytest.mark.parametrize("reset", ["query", "open"])
    def test_new_session_clears_snapshot_preserving_legacy_count(self, monkeypatch, reset):
        reader = ForceSerialReader(HandType.right)
        reader._on_data_received(self.position_frame())
        old_session = reader.get_position_snapshot()[0]
        self.reset_session(reader, monkeypatch, reset)
        assert reader.get_position_snapshot() == (old_session + 1, 0, None, [0.0] * 21)
        assert reader.position_frame_count == 1
        reader._on_data_received(self.position_frame(180.0))
        assert reader.get_position_snapshot()[:2] == (old_session + 1, 1)
        assert reader.get_position_snapshot()[3] == pytest.approx([math.pi] * 21)
        assert reader.position_frame_count == 2

    @staticmethod
    def reset_session(reader, monkeypatch, reset):
        if reset == "open":
            monkeypatch.setattr(reader._connection, "open", lambda *_args: True)
            reader._connection.serial_port = object()
            assert reader.openserial("/fake") is True
        else:
            class EmptySerialPort:
                in_waiting = 0

                def write(self, _data):
                    pass

                def reset_input_buffer(self):
                    pass

                def reset_output_buffer(self):
                    pass

            reader.serial_port = EmptySerialPort()
            assert reader.query_version_sync(retry_count=1, response_wait=0) is False

    def test_in_flight_prior_session_frame_cannot_repopulate_reset_snapshot(self, monkeypatch):
        reader = ForceSerialReader(HandType.right)
        handle_frame = reader._handler.handle_frame
        frame_started = threading.Event()
        finish_frame = threading.Event()

        def delayed_handle(frame):
            result = handle_frame(frame)
            frame_started.set()
            assert finish_frame.wait(timeout=1)
            return result

        monkeypatch.setattr(reader._handler, "handle_frame", delayed_handle)
        thread = threading.Thread(target=reader._on_data_received, args=(self.position_frame(),))
        thread.start()
        try:
            assert frame_started.wait(timeout=1)
            self.reset_session(reader, monkeypatch, "open")
        finally:
            finish_frame.set()
            thread.join(timeout=1)
        assert not thread.is_alive()
        assert reader.get_position_snapshot() == (1, 0, None, [0.0] * 21)
