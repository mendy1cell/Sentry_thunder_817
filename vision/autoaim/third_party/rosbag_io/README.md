# rosbag_io

`rosbag_io` is a lightweight C++20 library for reading, writing, inspecting, and
converting rosbag files without installing ROS. It supports ROS 1 bag files,
ROS 2 SQLite3 storage, and MCAP.

<img src="./img/ACE.jpg" width="200px">

## Features

- No ROS runtime, ROS headers, or typesupport dependency
- One `Reader`/`Writer` API for ROS 1 bag, ROS 2 SQLite3, and MCAP
- File-signature detection when reading; extension or explicit format selection
  when writing
- Sequential reads, topic metadata, message counts, time ranges, first-message
  lookup, and timestamp seek
- Typed decoding for common sensor messages in ROS 1 wire format and ROS 2 CDR
- Conversion in all directions between the three storage formats

## Supported formats

| Format | Read | Write | Detection / extension |
| --- | --- | --- | --- |
| ROS 1 bag | Yes | Yes | File signature / `.bag` |
| ROS 2 SQLite3 | Yes | Yes | File signature / `.db`, `.db3`, `.sqlite`, `.sqlite3` |
| ROS 2 MCAP | Yes | Yes | File signature / `.mcap` |

Input detection uses file contents, so an input file may have any extension.
Output extension matching is case-insensitive. An explicit `BagFormat` overrides
the output extension.

## Unified API

### Read a bag

```cpp
#include "rosbag_io/reader.hpp"

#include <iostream>

rosbag_io::Reader reader("recording.data"); // detected from the file signature

std::cout << rosbag_io::format_name(reader.format()) << '\n';
for (const rosbag_io::TopicMetadata &topic : reader.topics()) {
    std::cout << topic.name << " [" << topic.type << "]\n";
}

while (reader.has_next()) {
    rosbag_io::SerializedMessage message = reader.read_next();
    // message.data contains the serialized wire payload.
}
```

`message_count()` and `time_range()` provide summary information. Use
`seek(timestamp_ns)` to position the next sequential read, or
`read_first(topic_name)` to retrieve the first message for one topic.

### Write a bag

```cpp
#include "rosbag_io/writer.hpp"

rosbag_io::Writer writer(
        "output.mcap",
        {.format = rosbag_io::BagFormat::Mcap,
         .compression = rosbag_io::Compression::Zstd,
         .chunk_size = 768 * 1024,
         .profile = "ros2"});

writer.add_topic({.name = "/imu/data",
                  .type = "sensor_msgs/msg/Imu",
                  .serialization_format = "cdr",
                  .type_description_hash = "RIHS01_...",
                  .schema_encoding = "ros2msg",
                  .schema_data = "std_msgs/Header header\n..."});

writer.write({.topic_name = "/imu/data",
              .receive_timestamp = 1'700'000'000'000'000'000ULL,
              .send_timestamp = 1'700'000'000'000'000'000ULL,
              .sequence = 0,
              .data = serialized_payload});
writer.close();
```

`close()` is idempotent. Destruction also closes a writer, but calling `close()`
explicitly reports finalization errors to the caller. The high-level writer
replaces an existing output file. Use the lower-level SQLite API when append or
read/write modes are required.

### Copy or convert storage formats

The unified API can copy serialized messages while changing the container:

```cpp
rosbag_io::Reader reader("input.bag");
rosbag_io::Writer writer("output.mcap");

for (const auto &topic : reader.topics()) {
    writer.add_topic(topic);
}
while (reader.has_next()) {
    writer.write(reader.read_next());
}
writer.close();
```

The converter API additionally exposes statistics, callbacks, MCAP compression,
and chunk-size options:

```cpp
#include "rosbag_io/converter/converter.hpp"

#include <stdexcept>

rosbag_io::converter::Converter converter;
rosbag_io::converter::ConversionOptions options;
options.mcap_compression = "zstd";

const rosbag_io::converter::ConversionResult result =
        converter.ros1BagToMcap("input.bag", "output.mcap", options);
if (!result.success) {
    throw std::runtime_error(result.error_message);
}
```

Available functions are `ros1BagToSqlite()`, `ros1BagToMcap()`,
`sqliteToRos1Bag()`, `sqliteToMcap()`, `mcapToRos1Bag()`, and
`mcapToSqlite()`.

Storage conversion preserves serialized payloads and topic metadata; it does not
translate a payload between ROS 1 serialization and ROS 2 CDR. A consumer must
use metadata and payloads whose serialization format is appropriate for the
target ecosystem.

### Decode common messages

```cpp
#include "rosbag_io/message_decoder.hpp"

const rosbag_io::TopicMetadata &topic = reader.topics().front();
const rosbag_io::SerializedMessage serialized = reader.read_next();
const rosbag_io::message::Imu imu =
        rosbag_io::decode_imu(serialized.data, topic.serialization_format);
```

The decoder supports `Imu`, `PointCloud2`, `Image`, `CompressedImage`,
`Odometry`, `NavSatFix`, Livox `CustomMsg`, and several GNSS message types.
Malformed payloads and unsupported encodings throw exceptions; the library does
not print logs.

## Test coverage

The suite covers:

- ROS 1 and ROS 2 serialization primitives and message types
- CDR boundary conditions and invalid buffers
- SQLite create/open/read/write/seek behavior, including empty payloads
- All six storage-conversion directions and round trips
- Unified reader/writer round trips for ROS 1, SQLite3, and MCAP with Zstd/LZ4
- Format signature detection, extension inference, seeking, and failures
- Typed message decoding and malformed payload handling
- Standalone compilation of representative public headers
- Executable example smoke tests for all supported storage formats

## Repository layout

```text
src/rosbag_io/
  converter/       Storage conversion implementations
  message/         ROS-compatible and decoded message structures
  serialization/   ROS 1 and CDR codecs
  storage/         ROS 1, SQLite3, and MCAP backends
  reader.*         Unified reader API
  writer.*         Unified writer API
examples/          Runnable examples
tests/             Unit, integration, compile, and example tests
```

# Contact

QQ group: 1070252119

Email: 1709185482@qq.com

## License

Copyright (C) 2026 Yingjie Huang

Licensed under the MIT License. See [LICENSE.txt](LICENSE.txt).
