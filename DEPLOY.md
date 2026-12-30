# Run the platform on another computer, without Claude

The dashboard, Isaac Sim and the robot code run in Docker. The agent that drives a job runs on the host, against a
model served by llama.cpp on the same machine. Claude Code is not installed or needed.

## What the computer needs

| | |
|---|---|
| OS | Linux (tested: Ubuntu 24.04). Windows and macOS will not work: the setup uses Linux host networking |
| GPU | NVIDIA RTX. Tested on an RTX 5060 Laptop with 8 GB, driver 580.196.07, which is tight. NVIDIA's [stated requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html) are likely higher; check them |
| RAM | Tested with 23 GB |
| Disk | About 60 GB free: Isaac Sim image 23 GB, model 5.7 GB, llama.cpp 1.1 GB, plus caches and robots |
| Software | NVIDIA driver, Docker with Compose v2, NVIDIA Container Toolkit, git, Python 3.12 (standard library only) |

Internet is needed for the first setup. After that, jobs run locally (robot and camera files you add must be complete:
a USD that points to online assets still fetches them).

## 1. Check the GPU works inside Docker

```bash
nvidia-smi
docker run --rm --gpus all ubuntu nvidia-smi
```

Both must list your GPU. If the second fails, install the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

## 2. Get the code and build

```bash
git clone https://github.com/saumypranatree/Agentic_robotic_platform.git
cd Agentic_robotic_platform
git checkout feature/camera_gripper_check
mkdir -p jobs
docker compose build        # downloads Isaac Sim (large)
```

If the image download is refused, log in to NVIDIA's registry (`docker login nvcr.io`, needs a free NGC API key).

## 3. Install llama.cpp (the model server)

```bash
D=$HOME/.local/opt/llama.cpp-b13815
B=https://github.com/ggml-org/llama.cpp/releases/download/b13815
mkdir -p $D /tmp/llama && cd /tmp/llama
curl -fLO $B/llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
curl -fLO $B/cudart-llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
sha256sum -c <<'EOF'
d39b18d61535d2dd11d6012a1dd3222b339f72bc6cf1bfc9bfda489f863554d0  llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
38d4cafe98e9939aaef831f360598672c0e9e1621d88c2186c67905c2548cdf6  cudart-llama-b13815-bin-ubuntu-cuda-12.8-x64.tar.gz
EOF
for f in *.tar.gz; do tar xzf $f -C $D --strip-components=1; done
mkdir -p $HOME/.local/bin
printf '#!/bin/sh\nexport LD_LIBRARY_PATH="%s"\nexec "%s/llama-server" "$@"\n' $D $D > $HOME/.local/bin/llama-server
chmod +x $HOME/.local/bin/llama-server
export PATH=$HOME/.local/bin:$PATH
llama-server --list-devices      # must list your GPU
```

Stop if a checksum says FAILED.

## 4. Download the model (5.7 GB, Apache 2.0)

```bash
M=$HOME/.local/share/llama-models && mkdir -p $M && cd $M
curl -fL -C - -O https://huggingface.co/unsloth/Qwen3.5-9B-GGUF/resolve/main/Qwen3.5-9B-Q4_K_M.gguf
echo "03b74727a860a56338e042c4420bb3f04b2fec5734175f4cb9fa853daf52b7e8  Qwen3.5-9B-Q4_K_M.gguf" | sha256sum -c
```

## 5. Start it (every time)

Run from the repo folder, in this order. **The simulator must start before the model**, or the model takes GPU memory
the simulator needs and the simulator can crash.

```bash
docker compose up -d
python3 scripts/sim_cli.py wait          # repeat until it prints a robot list (first start takes several minutes)
nohup scripts/start_local_model.sh > jobs/model.log 2>&1 &
AGENT_RUNTIME=local nohup python3 scripts/agent_watcher.py > jobs/watcher.log 2>&1 &
```

Open http://localhost:8765 on the same computer.

`AGENT_RUNTIME=local` matters: without it the watcher tries to start Claude and every job fails.

## 6. Check it works

In the dashboard, upload a robot (URDF folder or USD) and a camera USD, then press "Add robot to the simulation".
The activity panel should show `Starting robot-orchestrator-agent (local model, ...)` and six stages. A job took 8 to 12
minutes on the tested laptop. Look at the camera picture yourself: the local model cannot see images.

## Stop

```bash
pkill -f scripts/agent_watcher.py
pkill -f "llama-server -m"
docker compose down
```

## Before you let anyone else use it

- **No login.** The dashboard answers only on the computer itself (127.0.0.1). The video stream port 49100 is open to
  your network. Keep the machine on a trusted network behind a firewall, and do not put it on the internet.
- **Your home folder is readable by the container** (`${HOME}:/host_home:ro` in `docker-compose.yml`), so the dashboard
  can load files by path. Run it under a separate user with nothing private in its home, or remove that line.
- **One robot per simulation session, one job at a time.**
- **Remote viewing from another computer has not been tested.**
