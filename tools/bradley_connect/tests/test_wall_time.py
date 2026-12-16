"""A drive's date: the comma starts with a stale clock and corrects it later, so GPS time and the latest clock win."""

from bradley_connect import logs, worker

STALE = 1_765_000_000.0      # what the comma's restored clock says at the start (a night weeks earlier)
REAL = 1_797_400_000.0       # the actual time of the drive
T0 = 5_000 * 10**9           # logMonoTime of the segment's first message


def segment(*, gps_at=None, clock_fixed_at=None, seconds=30):
  log = logs.schema()
  out = [log.Event.new_message(logMonoTime=T0 - 2 * 10**9, valid=True,
                               initData={"wallTimeNanos": int((STALE - 2) * 1e9), "version": "0.11"}).to_bytes()]
  for k in range(seconds):
    mono = T0 + k * 10**9
    out.append(log.Event.new_message(logMonoTime=mono, valid=True, carState={"vEgo": 20.0}).to_bytes())
    if k % 10 == 0:  # clocks: 0.1 Hz, the comma's clock as it is at that moment
      fixed = clock_fixed_at is not None and k >= clock_fixed_at
      out.append(log.Event.new_message(logMonoTime=mono + 1, valid=True, clocks={
        "wallTimeNanos": int(((REAL if fixed else STALE) + k) * 1e9)}).to_bytes())
    if gps_at is not None and k >= gps_at:
      out.append(log.Event.new_message(logMonoTime=mono + 2, valid=True, gpsLocationExternal={
        "latitude": 37.0, "longitude": -122.0, "hasFix": True, "unixTimestampMillis": int((REAL + k) * 1000)}).to_bytes())
  return logs._parse_segment(b"".join(out), "qlog")


def test_gps_time_dates_the_segment_over_a_stale_clock():
  seg = segment(gps_at=12)
  assert seg["wall_source"] == "gps" and abs(seg["wall"] - REAL) < 0.01


def test_a_clock_corrected_mid_segment_beats_the_start_time():
  seg = segment(clock_fixed_at=20)
  assert seg["wall_source"] == "clock" and abs(seg["wall"] - REAL) < 0.01


def test_with_nothing_better_the_start_clock_is_used_as_before():
  seg = segment()
  assert seg["wall_source"] == "clock" and abs(seg["wall"] - STALE) < 0.01  # an uncorrected clock: all one can say


def test_the_drive_start_prefers_gps_then_the_latest_clock():
  assert worker.drive_start([(STALE, "init"), (REAL, "gps"), (STALE + 5, "clock")]) == REAL
  assert worker.drive_start([(STALE, "clock"), (REAL, "clock")]) == REAL  # corrected later in the drive
  assert worker.drive_start([(STALE, None), (STALE + 60, None)]) == STALE  # old parses: the first, as before
  assert worker.drive_start([]) is None


def test_old_segments_are_reparsed_for_the_new_dates():
  assert logs.PARSE_VERSION >= 3
