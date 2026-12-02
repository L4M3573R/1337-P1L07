# Off-car services (the Unraid box, DR4L)

Services that read the drives the comma puller brings home and never run on the car. Their source lives here so it is
versioned with the fork; `offcar/build.sh <service> <tag>` builds an image on DR4L from this checkout, with the log
schema of this checkout. `offcar/test.sh` runs their tests on the PC.

| service | image / container | data on DR4L | what it does |
|---|---|---|---|
| `nnlc_trainer/` | `nnlc-trainer` | `/mnt/user/appdata/nnlc` | trains the personal steering model nightly, tests a candidate against the model that is on, runs the road trial, watches the model's health |
| `scorecard/` | `scorecard` | `/mnt/user/appdata/scorecard` | reads every settled drive once: a review of the drive (what the live watch would have shown) and a score for each system that only logs what it would do |

Start (one container per service; never two on the same data directory):

    docker run -d --name nnlc-trainer --restart unless-stopped -e NNLC_RLOGS=/comma -e TZ=America/New_York \
      -v /mnt/user/comma:/comma:ro -v /mnt/user/appdata/nnlc:/data -e NNLC_DATA=/data nnlc-trainer:<tag>
    docker run -d --name scorecard --restart unless-stopped --cpu-shares 256 -e TZ=America/New_York \
      -v /mnt/user/comma:/comma:ro -v /mnt/user/appdata/scorecard:/data scorecard:<tag>

Read the results on the PC with `scripts/scorecard.py` (the scores) and `scripts/scorecard.py --drive last` (a drive).
