FROM node:20-slim AS dashboard
WORKDIR /dashboard
COPY dashboard/package.json dashboard/package-lock.json dashboard/.npmrc ./
RUN npm ci
COPY dashboard/ ./
RUN npm run build

FROM nvcr.io/nvidia/isaac-sim:5.0.0
ENV ACCEPT_EULA=Y
COPY --from=dashboard /dashboard/dist /opt/dashboard
# The repo itself (lib/, scripts/, models/, usd/) is bind-mounted at run time
# by docker-compose.yml, so host edits apply without a rebuild.
WORKDIR /workspace/agentic_robotics
