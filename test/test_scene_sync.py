"""Tests for latest-only MuJoCo scene synchronization."""

# ========================================
# MODIFICATION START: verify non-blocking scene synchronization
# ========================================
from marvin.twin.scene_sync import SceneMailbox, SceneSynchronizer


def scene_snapshot(config_revision):
    return {
        "enabled": True,
        "config_revision": config_revision,
        "applied_revision": config_revision - 1,
        "physics_sequence": 0,
        "configuration": {
            "table": {},
            "object": {},
        },
        "actual_object_pose_wxyz": [0.0] * 7,
        "object_pose_source": "configured",
    }


def test_scene_mailbox_is_latest_only():
    mailbox = SceneMailbox()
    mailbox.submit_configuration(scene_snapshot(2))
    mailbox.submit_configuration(scene_snapshot(3))

    assert mailbox.consume_configuration()["config_revision"] == 3
    assert mailbox.consume_configuration() is None

    mailbox.publish_physics(
        {
            "applied_revision": 2,
            "object_pose_wxyz": [0.0] * 7,
        }
    )
    mailbox.publish_physics(
        {
            "applied_revision": 3,
            "object_pose_wxyz": [1.0] * 7,
        }
    )

    assert mailbox.consume_physics()["applied_revision"] == 3
    assert mailbox.consume_physics() is None


class FakeSceneClient:
    def __init__(self, snapshot):
        self.scene_snapshot = snapshot
        self.snapshot_calls = 0
        self.physics_calls = []

    def snapshot(self):
        self.snapshot_calls += 1
        return self.scene_snapshot

    def publish_physics(
        self,
        *,
        applied_revision,
        object_pose_wxyz,
    ):
        self.physics_calls.append(
            {
                "applied_revision": applied_revision,
                "object_pose_wxyz": list(object_pose_wxyz),
            }
        )
        return self.scene_snapshot


def test_synchronizer_pulls_each_revision_once_and_publishes_latest_physics():
    mailbox = SceneMailbox()
    client = FakeSceneClient(scene_snapshot(3))
    synchronizer = SceneSynchronizer(
        mailbox=mailbox,
        client=client,
    )

    synchronizer._sync_once()
    pulled = mailbox.consume_configuration()
    mailbox.publish_physics(
        {
            "applied_revision": 3,
            "object_pose_wxyz": [
                0.55,
                0.0,
                0.625,
                1.0,
                0.0,
                0.0,
                0.0,
            ],
        }
    )
    synchronizer._sync_once()

    assert pulled["config_revision"] == 3
    assert mailbox.consume_configuration() is None
    assert client.snapshot_calls == 2
    assert client.physics_calls == [
        {
            "applied_revision": 3,
            "object_pose_wxyz": [
                0.55,
                0.0,
                0.625,
                1.0,
                0.0,
                0.0,
                0.0,
            ],
        }
    ]
    assert synchronizer.status()["connected"] is True


# ========================================
# MODIFICATION START: recover after scene service revision reset
# ========================================
def test_synchronizer_accepts_lower_revision_after_service_restart():
    mailbox = SceneMailbox()
    client = FakeSceneClient(scene_snapshot(30))
    synchronizer = SceneSynchronizer(
        mailbox=mailbox,
        client=client,
    )

    synchronizer._sync_once()
    before_restart = mailbox.consume_configuration()
    client.scene_snapshot = scene_snapshot(1)

    synchronizer._sync_once()
    after_restart = mailbox.consume_configuration()

    assert before_restart["config_revision"] == 30
    assert after_restart["config_revision"] == 1
    assert after_restart["scene_service_epoch_reset"] is True
# ========================================
# MODIFICATION END: recover after scene service revision reset
# ========================================
# ========================================
# MODIFICATION END: verify non-blocking scene synchronization
# ========================================
