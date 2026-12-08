#! /usr/bin/env bash

cargo espflash save-image \
      --release \
      --merge \
      --skip-padding \
      --chip esp32s3 \
      --partition-table partitions.csv \
      -s 8mb \
      monad-merged.bin
