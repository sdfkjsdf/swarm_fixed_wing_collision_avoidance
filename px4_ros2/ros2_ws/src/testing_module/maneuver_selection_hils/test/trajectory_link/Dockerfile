ARG BASE=collision-avoidance:startup-readiness-20260923
FROM ${BASE}
COPY src/collision_avoidance/ /tmp/flight-src/
# Reuse the dependency build, but replace changed sources (including interfaces)
# by content, not by workstation timestamps.
RUN cd /tmp/flight-src && find . -type f -exec sh -ec 'for f do dst="/ros2_ws/src/collision_avoidance/$f"; if ! cmp -s "$f" "$dst"; then install -D -p "$f" "$dst"; touch "$dst"; fi; done' sh {} + && \
    diff -qr /tmp/flight-src /ros2_ws/src/collision_avoidance && \
    cd /ros2_ws && . /opt/ros/humble/setup.sh && . install/setup.sh && \
    MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select collision_avoidance --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
COPY guidance_receiver.sh /opt/link-test/guidance_receiver.sh
RUN chmod 755 /opt/link-test/guidance_receiver.sh
ENV GUIDANCE_BIN=/opt/link-test/guidance_receiver.sh
