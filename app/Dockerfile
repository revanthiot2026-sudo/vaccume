# ponytail: plain Node image. Railway's auto-builder fetches its tooling from GitHub
# releases at build time, and a GitHub outage failed every deploy; this needs only
# Docker Hub and npm.
FROM node:22-alpine
WORKDIR /app
COPY package*.json ./
RUN npm ci --omit=dev
COPY . .
CMD ["node", "server.js"]
