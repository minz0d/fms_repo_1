"""Local face enrollment and identity verification loop."""

import json
import time
from typing import Any

import cv2
import numpy as np

from camera import Camera
from face_database import FaceDatabase, normalized
from identity_cli import main, validate_user_id
from identity_model import IdentityModel
from identity_ui import initialize_identity_window, render_identity


def run(args: Any) -> None:
    """Execute the local GUI workflow and release owned resources on exit."""
    validate_user_id(args.user_id)
    model = IdentityModel()
    database = FaceDatabase(args.database)
    camera = None
    session_id = None
    try:
        template = database.template(args.user_id, model.model_sha)
        display_name = database.display_name(args.user_id, args.display_name)
        camera = Camera(args.camera)
        initialize_identity_window()
        enrolling = bool(
            args.enroll_now and (template is None or args.replace_enrollment)
        )
        samples, last_sample, last_seq, votes = [], 0, None, 0
        enrollment_delay = time.monotonic() + 3
        pending_departure = False
        away_since = None
        last_seen = time.monotonic()
        last_status = 0
        current_state = (
            'ENROLLING'
            if enrolling
            else 'VERIFYING'
            if template is not None
            else 'NOT_ENROLLED_PRESS_E'
        )
        print(
            json.dumps(
                {
                    'event': 'identity_app_ready',
                    'user_id': args.user_id,
                    'enrolling': enrolling,
                    'database': str(args.database),
                    'raw_images_saved': False,
                }
            ),
            flush=True,
        )
        while True:
            item = camera.latest()
            if item is None:
                time.sleep(0.02)
                continue
            stamp, seq, frame = item
            if seq == last_seq:
                time.sleep(0.005)
                continue
            last_seq = seq
            feature, face, quality = model.extract(frame)
            now = time.monotonic()
            similarity = (
                float(feature @ template)
                if feature is not None and template is not None
                else None
            )
            if enrolling:
                current_state = 'ENROLLING'
                if (
                    now >= enrollment_delay
                    and feature is not None
                    and now - last_sample >= 0.3
                ):
                    consistent = (
                        not samples
                        or float(feature @ normalized(np.mean(samples, axis=0))) >= 0.5
                    )
                    if consistent:
                        samples.append(feature.copy())
                        last_sample = now
                    else:
                        quality = 'KEEP_SAME_PERSON_LOOK_AT_THIS_CAMERA'
                    if len(samples) >= args.samples:
                        template = database.enroll(
                            args.user_id,
                            args.display_name,
                            samples,
                            model.model_sha,
                            args.replace_enrollment,
                        )
                        enrolling = False
                        pending_departure = True
                        away_since = None
                        current_state = 'ENROLLED_STEP_OUT_THEN_RETURN'
                        print(
                            json.dumps(
                                {
                                    'event': 'user_enrolled',
                                    'user_id': args.user_id,
                                    'samples': len(samples),
                                    'feature_dimension': 128,
                                    'database': str(args.database),
                                }
                            ),
                            flush=True,
                        )
            elif pending_departure:
                current_state = 'ENROLLED_STEP_OUT_THEN_RETURN'
                # Require a gap before comparing newly captured frames to enrollment.
                if face is None:
                    away_since = away_since or now
                    if now - away_since >= 1:
                        pending_departure = False
                        votes = 0
                        current_state = 'VERIFYING_RETURN_TO_CAMERA'
                else:
                    away_since = None
            elif template is not None:
                if feature is not None:
                    last_seen = now
                    votes = votes + 1 if similarity >= args.threshold else 0
                    if similarity < args.threshold:
                        database.end_session(session_id)
                        session_id = None
                        current_state = 'IDENTITY_NOT_MATCHED'
                    elif votes >= 5:
                        if session_id is None:
                            session_id = database.new_session(args.user_id, similarity)
                            print(
                                json.dumps(
                                    {
                                        'event': 'local_demo_login',
                                        'user_id': args.user_id,
                                        'cosine_similarity': similarity,
                                        'liveness_verified': False,
                                        'scope': 'LOCAL_FACE_IDENTITY_DEMO',
                                    }
                                ),
                                flush=True,
                            )
                        current_state = 'LOCAL_DEMO_LOGGED_IN'
                    else:
                        current_state = f'CHECKING_IDENTITY_{votes}/5'
                else:
                    votes = 0
                    if now - last_seen > 1:
                        database.end_session(session_id)
                        session_id = None
                        current_state = 'VERIFYING'
            last_status = render_identity(
                frame,
                face,
                session_id,
                display_name,
                args,
                current_state,
                quality,
                samples,
                similarity,
                pending_departure,
                template,
                now,
                last_status,
            )
            key = cv2.waitKey(1) & 255
            if key == ord('q'):
                break
            if key == ord('e'):
                if template is None or args.replace_enrollment:
                    enrolling = True
                    samples = []
                    enrollment_delay = now + 2
                else:
                    print(
                        'Existing enrollment preserved. Use --replace-enrollment for an intentional update.',
                        flush=True,
                    )
            if key == ord('l'):
                database.end_session(session_id)
                session_id = None
                votes = 0
                pending_departure = True
                away_since = None
    finally:
        database.end_session(session_id)
        database.close()
        if camera:
            camera.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
