"""Local identity experiment; this does not authorize production sessions."""

import sqlite3
import time
import uuid
from pathlib import Path
from typing import Any

import numpy as np


def normalized(value: Any) -> np.ndarray:
    value = np.asarray(value, np.float32).reshape(-1)
    if (
        value.size != 128
        or not np.isfinite(value).all()
        or np.linalg.norm(value) < 1e-8
    ):
        raise ValueError('Expected a finite, nonzero 128-dimensional SFace feature')
    return value / np.linalg.norm(value)


class FaceDatabase:
    def __init__(self, path: Any) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.parent.chmod(0o700)
        self.connection = sqlite3.connect(path)
        path.chmod(0o600)
        self.connection.execute('PRAGMA foreign_keys=ON')
        self.connection.executescript("""
            CREATE TABLE IF NOT EXISTS users (
                user_id TEXT PRIMARY KEY, display_name TEXT NOT NULL, created_at REAL NOT NULL);
            CREATE TABLE IF NOT EXISTS face_samples (
                sample_id INTEGER PRIMARY KEY, user_id TEXT NOT NULL REFERENCES users(user_id) ON DELETE CASCADE,
                embedding BLOB NOT NULL, model_sha256 TEXT NOT NULL, created_at REAL NOT NULL);
            CREATE TABLE IF NOT EXISTS face_templates (
                user_id TEXT PRIMARY KEY REFERENCES users(user_id) ON DELETE CASCADE,
                embedding BLOB NOT NULL, feature_dimension INTEGER NOT NULL CHECK(feature_dimension=128),
                sample_count INTEGER NOT NULL, model_sha256 TEXT NOT NULL, updated_at REAL NOT NULL);
            CREATE TABLE IF NOT EXISTS demo_sessions (
                session_id TEXT PRIMARY KEY, user_id TEXT NOT NULL REFERENCES users(user_id) ON DELETE CASCADE,
                similarity REAL NOT NULL, created_at REAL NOT NULL, expires_at REAL NOT NULL,
                ended_at REAL, scope TEXT NOT NULL, liveness_verified INTEGER NOT NULL DEFAULT 0 CHECK(liveness_verified=0));
        """)

    def template(self, user_id: str, model_sha: str) -> np.ndarray | None:
        """Return the enrolled vector or None; reject mismatched model hashes."""
        row = self.connection.execute(
            'SELECT embedding,model_sha256 FROM face_templates WHERE user_id=?',
            (user_id,),
        ).fetchone()
        if row is None:
            return None
        if row[1] != model_sha:
            raise ValueError(
                'Stored model differs from current recognition model; enroll with the matching model'
            )
        return normalized(np.frombuffer(row[0], dtype='<f4'))

    def enroll(
        self,
        user_id: str,
        display_name: str,
        samples: Any,
        model_sha: str,
        replace: bool = False,
    ) -> np.ndarray:
        """Save normalized samples and a centroid atomically; preserve existing data by default."""
        vectors = [normalized(v) for v in samples]
        if len(vectors) < 5:
            raise ValueError('At least five accepted samples required')
        centroid = normalized(np.mean(vectors, axis=0))
        now = time.time()
        with self.connection:
            exists = self.connection.execute(
                'SELECT 1 FROM face_templates WHERE user_id=?', (user_id,)
            ).fetchone()
            if exists and not replace:
                raise ValueError('User already enrolled; existing template preserved')
            self.connection.execute(
                'INSERT INTO users(user_id,display_name,created_at) VALUES(?,?,?) ON CONFLICT(user_id) DO UPDATE SET display_name=excluded.display_name',
                (user_id, display_name, now),
            )
            self.connection.execute(
                'DELETE FROM face_samples WHERE user_id=?', (user_id,)
            )
            self.connection.executemany(
                'INSERT INTO face_samples(user_id,embedding,model_sha256,created_at) VALUES(?,?,?,?)',
                [(user_id, v.astype('<f4').tobytes(), model_sha, now) for v in vectors],
            )
            self.connection.execute(
                'INSERT INTO face_templates VALUES(?,?,?,?,?,?) ON CONFLICT(user_id) DO UPDATE SET embedding=excluded.embedding,sample_count=excluded.sample_count,model_sha256=excluded.model_sha256,updated_at=excluded.updated_at',
                (
                    user_id,
                    centroid.astype('<f4').tobytes(),
                    128,
                    len(vectors),
                    model_sha,
                    now,
                ),
            )
        return centroid

    def new_session(self, user_id: str, similarity: float) -> str:
        session_id = uuid.uuid4().hex
        now = time.time()
        with self.connection:
            self.connection.execute(
                'INSERT INTO demo_sessions VALUES(?,?,?,?,?,NULL,?,0)',
                (
                    session_id,
                    user_id,
                    float(similarity),
                    now,
                    now + 300,
                    'LOCAL_FACE_IDENTITY_DEMO',
                ),
            )
        return session_id

    def end_session(self, session_id: str | None) -> None:
        if session_id:
            with self.connection:
                self.connection.execute(
                    'UPDATE demo_sessions SET ended_at=COALESCE(ended_at,?) WHERE session_id=?',
                    (time.time(), session_id),
                )

    def close(self) -> None:
        self.connection.close()

    def display_name(self, user_id: str, fallback: str) -> str:
        """Read a local profile name; return fallback for an unenrolled user."""
        row = self.connection.execute(
            'SELECT display_name FROM users WHERE user_id=?', (user_id,)
        ).fetchone()
        return row[0] if row else fallback
