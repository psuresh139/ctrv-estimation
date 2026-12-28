FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MPLCONFIGDIR=/tmp/matplotlib
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates cmake g++ make libeigen3-dev python3 python3-venv && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv /opt/ctrv
ENV PATH=/opt/ctrv/bin:${PATH}
WORKDIR /app
COPY requirements.txt ./
RUN python -m pip install --no-cache-dir -r requirements.txt
COPY CMakeLists.txt ./
COPY include/ include/
COPY src/ src/
COPY python/ python/
COPY tests/ tests/
COPY data/ data/
COPY examples/ examples/
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel 2 && ctest --test-dir build --output-on-failure && python -B tests/invariants.py && python -B tests/gates.py && python -B tests/parity.py && python -B tests/limits.py
CMD ["python", "-B", "examples/gps_outage.py", "/output"]
