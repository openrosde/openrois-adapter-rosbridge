# Image of the adapter, with a gateway of OpenRoIS and its MCP server, which needs no ROS.
# It runs on the computer of a session of OpenRoSDE, whose 'rosbridge' it reaches on port 9090.
#
# Usage: docker build -t openrois-adapter-rosbridge . && docker run --rm --network host openrois-adapter-rosbridge --config robots/turtlebot3-ros2.yaml
FROM python:3.13-slim

WORKDIR /adapter
COPY pyproject.toml README.md LICENSE NOTICE ./
COPY src/ src/
COPY robots/ robots/
RUN pip install --no-cache-dir . 'openrois-gateway>=0.2.0,<0.3' 'openrois-mcp>=0.2.0,<0.3'

ENTRYPOINT ["openrois-adapter-rosbridge"]
