# Docker Setup

This project supports running the ROS 2 `api` bridge in Docker, without installing ROS 2 on the host machine.

## Prerequisites

- Colima
- Docker CLI
- Docker Compose plugin

## 1. Start container runtime

```bash
colima start --arch aarch64 --cpu 4 --memory 8
```

## 2. Start ROS API service

From repository root (`/kinova-ros`):

```bash
docker compose up --build ros-api
```

This builds `docker/Dockerfile.api`, installs dependencies for `src/api` only with `rosdep`, compiles the `api` package, and starts:

- `ros2 run api api_server --ros-args -p host:=0.0.0.0 -p port:=8080`

## Dependency source of truth

- ROS runtime/system dependencies: `src/**/package.xml` (resolved by `rosdep`)
- Python package metadata for ROS packages: each package `setup.py`
- Workspace `pyproject.toml`: not used by ROS/colcon runtime in this Docker flow

## 3. Verify service

From another terminal:

```bash
curl http://localhost:8080/health
curl http://localhost:8080/state
```

## Useful commands

```bash
# Start in background
docker compose up -d --build ros-api

# View logs
docker compose logs -f ros-api

# Stop
docker compose down
```

## Optional: skip automatic rosdep

If you already preinstalled dependencies and want faster startup:

```bash
ROSDEP_AUTO_INSTALL=0 docker compose up --build ros-api
```

## Notes

- HTTP port exposed to host: `8080`
- Source-of-truth compose file: `docker-compose.yml`
- Image definition: `docker/Dockerfile.api`
