FROM fpv-coursework:ardupilot

RUN python3 -m pip install --no-cache-dir coverage==7.6.1 pytest-cov==5.0.0

WORKDIR /workspace/kursova
