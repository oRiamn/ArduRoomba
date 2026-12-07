# syntax=docker/dockerfile:1

# Multi-stage build: everything heavy (npm install, vite build) happens in
# throw-away stages. The final image only receives the finished artefacts
# (production node_modules, sources, built web UI): nothing to install or
# compile at runtime, so the container is up in a fraction of a second.
#
# The two build stages are pinned to $BUILDPLATFORM: the output (JS only, no
# native addon) is platform independent, so multi-arch builds never run npm
# under QEMU emulation.

ARG NODE_VERSION=26

# --- 1. build the React web interface ----------------------------------------
FROM --platform=$BUILDPLATFORM node:${NODE_VERSION}-alpine AS web
WORKDIR /web
COPY web/package.json web/package-lock.json ./
RUN --mount=type=cache,target=/root/.npm \
    npm ci --no-audit --no-fund
COPY web/ ./
RUN npm run build

# --- 2. production dependencies only -----------------------------------------
FROM --platform=$BUILDPLATFORM node:${NODE_VERSION}-alpine AS deps
WORKDIR /app
COPY package.json package-lock.json ./
RUN --mount=type=cache,target=/root/.npm \
    npm ci --omit=dev --ignore-scripts --no-audit --no-fund

# --- 3. runtime: Express server + built interface ----------------------------
FROM node:${NODE_VERSION}-alpine
ENV NODE_ENV=production \
    ROOMBA_PORT=8080 \
    ROOMBA_TZ=Europe/Paris \
    ROOMBA_SCHEDULE="" \
    ROOMBA_DATA_FILE=/data/state.json
WORKDIR /app
RUN apk add --no-cache su-exec \
    && mkdir /data && chown node:node /data
# least-changing layers first, so a code-only change re-pushes a tiny layer
COPY --from=deps --chown=node:node /app/node_modules ./node_modules
COPY --from=web  --chown=node:node /web/dist ./web/dist
COPY package.json ./
COPY src ./src
COPY docker-entrypoint.sh /usr/local/bin/docker-entrypoint.sh

VOLUME /data
# starts as root only to fix the volume's ownership, then runs as "node"
ENTRYPOINT ["docker-entrypoint.sh"]
EXPOSE 8080

HEALTHCHECK --interval=30s --timeout=3s --start-period=2s --start-interval=1s --retries=3 \
    CMD node -e "fetch('http://127.0.0.1:'+process.env.ROOMBA_PORT+'/healthz').then(r=>process.exit(r.ok?0:1),()=>process.exit(1))"

CMD ["node", "src/index.js"]
