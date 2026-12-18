# Web Service

Python으로 고객 앱 API를 제공합니다. 관리자용 웹 화면은 범위에서 제외합니다.

## 연동 범위

고객 요청을 HTTP 또는 HTTPS로 받아 Main Control에 TCP로 전달합니다. DB 접속은 Main Control이 담당합니다.

## 통합 전 검증

인증 실패, 중복 호출, 시간 초과 및 오류 응답을 고객 앱과 함께 검증합니다.
