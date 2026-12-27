# DiPPeR (ICRA 2024) - inference with the released weights on unseen mazes. No ROS, no training.
#
#   docker build -t dipper:demo .
#   bash docker/fetch_weights.sh weights                # 335 MB from Hugging Face
#   docker run --rm --init --gpus all --network none -v "$PWD/weights:/weights:ro" dipper:demo
#
# Longer runs: see docker/run_demo.sh. CPU only also works (slower): leave out --gpus.
FROM python:3.9-slim-bookworm

# The versions of conda_environment.yaml. diffusers 0.11.1 matters: the code asks for 1000
# steps from a 100-step schedule, which that version caps at 100 and later ones refuse.
RUN pip install --no-cache-dir torch==1.12.1+cu116 torchvision==0.13.1+cu116 \
        --extra-index-url https://download.pytorch.org/whl/cu116 \
 && pip install --no-cache-dir numpy==1.23.3 opencv-python-headless==4.6.0.66 \
        diffusers==0.11.1 huggingface-hub==0.11.1 tqdm==4.64.1 pillow==9.5.0 pyyaml==6.0.1

COPY . /opt/dipper
RUN useradd --create-home --uid 1001 demo && mkdir -p /out && chown demo /out
USER demo
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
WORKDIR /opt/dipper
CMD ["bash", "docker/run_demo.sh"]
