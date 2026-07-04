# AutoPulse dashboard image.
#
# Stage one builds the static bundle with the node toolchain. Stage two serves
# it with nginx. The runtime listens on 8080 so it can run as an unprivileged
# user, since binding port 80 would require root. Compose and k8s map the public
# port to 8080.

# Build context for this image is the dashboard directory. See docker-compose.yml.

FROM node:24-alpine AS build

WORKDIR /app

# Install against the lockfile first for a cached, reproducible dependency layer.
COPY package.json package-lock.json ./
RUN npm ci

COPY . .
RUN npm run build

FROM nginx:1.27-alpine AS runtime

# Replace the default site with our config. It proxies the API and WebSocket to
# the backend and turns on gzip.
COPY nginx.conf /etc/nginx/nginx.conf

# Ship the compiled bundle.
COPY --from=build /app/dist /usr/share/nginx/html

# Make the paths nginx writes to owned by the unprivileged nginx user so the
# server runs without root. The pid and temp paths are redirected to /tmp in
# nginx.conf, which stays writable under a read only root filesystem.
RUN chown -R nginx:nginx /usr/share/nginx/html

USER nginx

EXPOSE 8080

HEALTHCHECK --interval=10s --timeout=3s --start-period=5s --retries=3 \
    CMD wget --spider -q http://127.0.0.1:8080/ || exit 1

CMD ["nginx", "-g", "daemon off;"]
