# tf-bag-coverage

Does a ROS 2 recording contain transforms at the timestamps of your laser scans? Inspect the bag offline before replaying a navigation stack. The CLI follows each sensor frame to a target through the nearest common ancestor, counts uncovered messages and reports the first ten failing timestamps with the responsible edges.

[Try the four ROS 2 checks in Colab](https://colab.research.google.com/github/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb) · [Notebook source](https://github.com/phamthitamtcglll-arch/diffdrive-motion-tests/blob/main/docs/ros2-checks.ipynb)

*Chạy thử cả bốn công cụ bằng dữ liệu mẫu, không cần cài ROS.*

## Chạy nhanh · Tiếng Việt

Trong thư mục repo, dùng môi trường Python 3.10 trở lên. Không cần cài ROS. Sau khi cài đặt, lệnh `demo` tạo bản ghi MCAP. Lệnh kiểm tra cuối trả mã 1 vì ba trong số 11 bản tin nằm giữa hai mẫu TF cách nhau 400 ms, vượt ngưỡng 150 ms do người dùng đặt.

```sh
python -m pip install .
tf-coverage demo demo-gap --gap
tf-coverage check demo-gap --sensor /scan --target odom
tf-coverage check demo-gap --sensor /scan --target odom --max-gap-ms 150
```

Với dữ liệu của bạn, thay `demo-gap` bằng thư mục bag có `metadata.yaml`. Tệp ghi và tên hệ tọa độ có thể chứa dữ liệu riêng tư. Chỉ mở bản ghi đáng tin cậy và kiểm tra JSON trước khi chia sẻ.

## Quickstart · English

In a clean Python 3.10+ environment, from this repository:

```sh
python -m pip install .
tf-coverage demo demo-full --storage SQLITE3
tf-coverage check demo-full --sensor /scan --target odom
python -m unittest discover -s tests -v
```

The new directory contains 11 synthetic scans, one static laser mount and a dynamic odom → base edge. Expect 11/11 covered. Use `--gap` to omit three transforms. By default all 11 stamps are still bracketed. With `--max-gap-ms 150` only 8 meet the stricter policy. An exact TF sample is always accepted. The gap threshold is an optional user policy, not a TF2 interpolation rule.

For your own trusted recording, use a ROS 2 bag directory containing `metadata.yaml`. The [rosbags](https://ternaris.gitlab.io/rosbags/topics/rosbag2.html) reader uses standard Jazzy CDR definitions. Select one message topic with a top-level Header and override TF topic names if needed:

```sh
tf-coverage check run-01 --sensor /robot/scan --target map --tf /robot/tf --tf-static /robot/tf_static
```

## Reading the JSON

Exit **0** means all stamps are supported under the chosen policy. **1** means at least one stamp is uncovered. **2** means unusable input. Each scan is counted once in `uncovered`, and once per distinct reason in `reasons`. A scan can fail on several edges. The first ten examples include the source frame and original integer timestamp in nanoseconds.

| Reason | Meaning | What to inspect |
|---|---|---|
| before_first / after_last | A required dynamic edge starts late or ends early. | Compare clock domains and recording boundaries. The delta is distance to the closest boundary in ns. |
| wide_gap | The two bracketing stamps are too far apart. | Check transform cadence. The delta is the full bracket width in ns. |
| disconnected | Source and target have no common ancestor. | Verify frame names, remaps and recording of static transforms. |
| zero_stamp | The sensor asks for time zero. | Supply a measurement timestamp. A latest-transform query cannot establish timestamp coverage. |

## Scope and verification

A [Nav2 report](https://github.com/ros-navigation/navigation2/issues/3352) illustrates a common timing symptom. This checker answers a narrower question about the entire recording. It ignores transport order across topics, cache eviction, latency, filter queues, transform values, quaternion validity and the duration of a scan. It does not explain every live message drop. Use ROS tools such as `tf2_monitor` for live timing.

The graph must have one parent per child with no cycles or static/dynamic conflicts. Static edges are timeless. Dynamic edges require an exact sample or bracketing samples. Source and target equality needs no edges. Split recordings with clock resets, reparenting or reversed per-stream header times. The index stores sensor stamps and unique per-edge TF times in memory. CDR messages are decoded one at a time. Custom message definitions and ROS 1 bags are out of scope.

CI generates complete and sparse examples for MCAP and SQLite3. A separate Jazzy job compares 60 timestamp queries on a small fixed tree with `tf2_ros.Buffer.can_transform`, including inverse paths, shared ancestors and disconnected frames. The optional gap policy is tested separately.

[Contributing](CONTRIBUTING.md) · [MIT](LICENSE) covers the original code and example generator. NumPy, rosbags and ROS 2 are separate dependencies under their own licenses.
