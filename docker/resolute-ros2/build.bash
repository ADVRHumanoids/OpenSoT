#!/bin/bash

set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd $DIR

docker compose down
docker compose build --pull
docker compose up -d 
docker compose exec dev ./scripts/build.bash