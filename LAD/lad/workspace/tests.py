import os
from unittest import mock

from django.contrib.auth.models import User
from django.test import TestCase
from rest_framework.test import APIClient

from .models import Canvas
from .qcar import clean_qcar_ip, clean_qcar_username, decrypt_password, qcar_connection

URL = "/api/workspace/canvases/"


class QCarFieldTests(TestCase):
    def test_ip_must_be_a_private_ipv4(self):
        self.assertEqual(clean_qcar_ip(" 192.168.1.50 "), "192.168.1.50")
        for bad in ("", "qcar.local", "127.0.0.1", "0.0.0.0", "8.8.8.8", "::1", "224.0.0.1", "1.2.3"):
            with self.assertRaises(ValueError, msg=bad):
                clean_qcar_ip(bad)

    def test_public_ip_needs_the_server_switch(self):
        with mock.patch.dict(os.environ, {"QCAR_ALLOW_PUBLIC_IP": "true"}):
            self.assertEqual(clean_qcar_ip("8.8.8.8"), "8.8.8.8")

    def test_username_cannot_be_an_ssh_option(self):
        self.assertEqual(clean_qcar_username(""), "nvidia")
        self.assertEqual(clean_qcar_username("lab_user-1"), "lab_user-1")
        for bad in ("-oProxyCommand=x", "a b", "a;b", "a@b", "$(id)"):
            with self.assertRaises(ValueError, msg=bad):
                clean_qcar_username(bad)


class QCarWorkspaceApiTests(TestCase):
    def setUp(self):
        self.user = User.objects.create_user("student", password="pw")
        self.client = APIClient()
        self.client.force_authenticate(self.user)

    def _create(self, **extra):
        return self.client.post(URL, {"name": "car", **extra}, format="json")

    def test_plain_workspace_has_no_qcar_connection(self):
        r = self._create(qcar_ip="192.168.1.50", qcar_password="x")
        self.assertEqual(r.status_code, 201, r.data)
        self.assertFalse(r.data["connect_to_qcar"])
        self.assertIsNone(r.data["qcar_ip"])
        self.assertFalse(r.data["qcar_has_password"])

    def test_qcar_workspace_stores_the_connection(self):
        r = self._create(connect_to_qcar=True, qcar_ip="192.168.1.50",
                         qcar_username="nvidia", qcar_password="s3cret pw")
        self.assertEqual(r.status_code, 201, r.data)
        self.assertEqual(r.data["qcar_ip"], "192.168.1.50")
        self.assertTrue(r.data["qcar_has_password"])
        self.assertNotIn("qcar_password", r.data)
        self.assertNotIn("qcar_password_enc", r.data)

        canvas = Canvas.objects.get(id=r.data["id"])
        self.assertNotIn("s3cret", canvas.qcar_password_enc)
        self.assertEqual(decrypt_password(canvas.qcar_password_enc), "s3cret pw")
        conn = qcar_connection(canvas)
        self.assertEqual((conn.ip, conn.username, conn.password), ("192.168.1.50", "nvidia", "s3cret pw"))
        self.assertEqual(conn.rosbridge_ws, "ws://192.168.1.50:9090")

        net = self.client.get(f"{URL}{canvas.id}/qcar_network/")
        self.assertEqual(net.data["qcar_rosbridge_ws"], "ws://192.168.1.50:9090")

    def test_qcar_workspace_needs_ip_and_password(self):
        self.assertEqual(self._create(connect_to_qcar=True, qcar_password="x").status_code, 400)
        self.assertEqual(self._create(connect_to_qcar=True, qcar_ip="192.168.1.50").status_code, 400)
        self.assertEqual(
            self._create(connect_to_qcar=True, qcar_ip="8.8.8.8", qcar_password="x").status_code, 400)
        self.assertEqual(
            self._create(connect_to_qcar=True, qcar_ip="192.168.1.50", qcar_username="-oX",
                         qcar_password="x").status_code, 400)

    def test_update_keeps_the_password_when_left_empty(self):
        r = self._create(connect_to_qcar=True, qcar_ip="192.168.1.50", qcar_password="first")
        cid = r.data["id"]
        r = self.client.patch(f"{URL}{cid}/", {"qcar_ip": "10.0.0.7", "qcar_username": "lab"}, format="json")
        self.assertEqual(r.status_code, 200, r.data)
        conn = qcar_connection(Canvas.objects.get(id=cid))
        self.assertEqual((conn.ip, conn.username, conn.password), ("10.0.0.7", "lab", "first"))

        r = self.client.patch(f"{URL}{cid}/", {"qcar_password": "second"}, format="json")
        self.assertEqual(qcar_connection(Canvas.objects.get(id=cid)).password, "second")

        # Renaming a QCar workspace does not need the connection again.
        self.assertEqual(self.client.patch(f"{URL}{cid}/", {"name": "x"}, format="json").status_code, 200)

    def test_turning_qcar_off_forgets_the_connection(self):
        r = self._create(connect_to_qcar=True, qcar_ip="192.168.1.50", qcar_password="first")
        cid = r.data["id"]
        self.client.patch(f"{URL}{cid}/", {"connect_to_qcar": False}, format="json")
        canvas = Canvas.objects.get(id=cid)
        self.assertEqual((canvas.qcar_ip, canvas.qcar_username, canvas.qcar_password_enc), (None, "", ""))
        self.assertEqual(self.client.get(f"{URL}{cid}/qcar_network/").status_code, 400)

    def test_another_user_cannot_read_the_connection(self):
        r = self._create(connect_to_qcar=True, qcar_ip="192.168.1.50", qcar_password="first")
        other = APIClient()
        other.force_authenticate(User.objects.create_user("other", password="pw"))
        self.assertEqual(other.get(f"{URL}{r.data['id']}/qcar_network/").status_code, 404)

    def test_policy_staff_and_off(self):
        body = dict(connect_to_qcar=True, qcar_ip="192.168.1.50", qcar_password="x")
        with mock.patch.dict(os.environ, {"QCAR_WORKSPACES": "off"}):
            self.assertEqual(self._create(**body).status_code, 400)
            self.assertFalse(self.client.get("/api/config/network/").data["qcar_workspaces"])
        with mock.patch.dict(os.environ, {"QCAR_WORKSPACES": "staff"}):
            self.assertEqual(self._create(**body).status_code, 400)
            self.user.is_staff = True
            self.user.save()
            self.assertEqual(self._create(**body).status_code, 201)

    def test_network_config_never_carries_a_robot_address(self):
        data = self.client.get("/api/config/network/").data
        self.assertTrue(data["qcar_workspaces"])
        self.assertFalse([k for k in data if k.startswith("qcar_") and k != "qcar_workspaces"])
