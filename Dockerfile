# RDA planner: the examples of this repository without a display, each trajectory
# checked for contact by code that uses neither the planner nor ir-sim. CPU only.
#
#   docker build -t rda_planner:demo .
#   docker run --rm rda_planner:demo          # four examples, a few minutes
#   docker run --rm rda_planner:demo python docker/demo.py --help   # other scenes
FROM python:3.9-slim-bookworm

# gctl imports tkinter
RUN apt-get update && apt-get install -y --no-install-recommends libtk8.6 && rm -rf /var/lib/apt/lists/*

# pynput (keyboard control of ir-sim) needs evdev and so kernel headers: it is
# installed without its dependencies and used with its dummy backend
RUN pip install --no-cache-dir \
      cvxpy==1.5.2 ecos==2.0.14 numpy==1.26.4 pathos==0.3.2 matplotlib==3.9.2 gctl==1.2 \
      opencv-python-headless==4.10.0.84 imageio==2.36.0 scikit-learn==1.5.2 scikit-image==0.24.0 \
      shapely==2.0.6 six==1.16.0 pyyaml==6.0.2 loguru==0.7.2 tabulate==0.9.0 \
    && pip install --no-cache-dir --no-deps pynput==1.7.7 ir-sim==2.4.0 \
    # ir-sim selects a window backend when it is imported
    && sed -i 's/TkAgg/Agg/' /usr/local/lib/python3.9/site-packages/irsim/env/env_base.py

RUN useradd -m demo
COPY . /opt/rda
WORKDIR /opt/rda
ENV MPLBACKEND=Agg PYNPUT_BACKEND=dummy PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
USER demo
CMD ["python", "docker/demo.py"]
