from fastapi.testclient import TestClient

from amo_main_control.adapters.http.app import create_app


def test_health_reports_up() -> None:
    client = TestClient(create_app())
    response = client.get('/api/health')
    assert response.status_code == 200
    assert response.json() == {'status': 'UP'}
