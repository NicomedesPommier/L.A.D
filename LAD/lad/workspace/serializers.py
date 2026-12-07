from rest_framework import serializers
from .models import Canvas, WorkspaceFile, CustomMesh
from .paths import clean_workspace_path
from .qcar import clean_qcar_ip, clean_qcar_username, encrypt_password, user_may_use_qcar


class WorkspaceFileSerializer(serializers.ModelSerializer):
    """Serializer for workspace files"""
    name = serializers.ReadOnlyField()
    full_docker_path = serializers.ReadOnlyField()

    def validate_path(self, value):
        # Block path traversal: the stored path is concatenated onto the canvas
        # Docker dir and used in docker exec, so '..'/absolute paths must never
        # reach the model. See workspace/paths.py.
        try:
            return clean_workspace_path(value)
        except ValueError as e:
            raise serializers.ValidationError(str(e))

    class Meta:
        model = WorkspaceFile
        fields = [
            "id",
            "path",
            "name",
            "file_type",
            "content",
            "full_docker_path",
            "created_at",
            "updated_at",
        ]
        read_only_fields = ["id", "created_at", "updated_at"]


class CanvasSerializer(serializers.ModelSerializer):
    """Serializer for canvas/workspace.

    A QCar workspace (`connect_to_qcar`) carries the robot's own connection:
    `qcar_ip`, `qcar_username` and a write-only `qcar_password`. The password is
    stored encrypted and never returned; `qcar_has_password` says whether one is
    saved. Sending an empty password on update keeps the saved one.
    """
    docker_path = serializers.ReadOnlyField()
    files = WorkspaceFileSerializer(many=True, read_only=True)
    file_count = serializers.SerializerMethodField()
    qcar_ip = serializers.CharField(required=False, allow_blank=True, allow_null=True)
    qcar_username = serializers.CharField(required=False, allow_blank=True)
    qcar_password = serializers.CharField(
        write_only=True, required=False, allow_blank=True, trim_whitespace=False, max_length=256
    )
    qcar_has_password = serializers.SerializerMethodField()

    class Meta:
        model = Canvas
        fields = [
            "id",
            "name",
            "description",
            "docker_path",
            "files",
            "file_count",
            "is_active",
            "connect_to_qcar",
            "qcar_ip",
            "qcar_username",
            "qcar_password",
            "qcar_has_password",
            "created_at",
            "updated_at",
        ]
        read_only_fields = ["id", "created_at", "updated_at"]

    def get_file_count(self, obj):
        return obj.files.count()

    def get_qcar_has_password(self, obj):
        return bool(obj.qcar_password_enc)

    def validate(self, attrs):
        instance = self.instance
        was_qcar = bool(instance and instance.connect_to_qcar)
        is_qcar = attrs.get("connect_to_qcar", was_qcar)
        touches_qcar = any(k in attrs for k in ("connect_to_qcar", "qcar_ip", "qcar_username", "qcar_password"))
        password = attrs.pop("qcar_password", None)

        if not is_qcar:
            if "connect_to_qcar" in attrs:
                # Turned off (or never on): forget the robot's connection.
                attrs.update(qcar_ip=None, qcar_username="", qcar_password_enc="")
            else:
                attrs.pop("qcar_ip", None)
                attrs.pop("qcar_username", None)
            return attrs

        if not touches_qcar:
            return attrs

        request = self.context.get("request")
        if not user_may_use_qcar(getattr(request, "user", None)):
            raise serializers.ValidationError(
                {"connect_to_qcar": "QCar workspaces are not enabled for this account on this server."}
            )

        ip = attrs.get("qcar_ip", instance.qcar_ip if instance else None)
        if not ip:
            raise serializers.ValidationError({"qcar_ip": "Enter the QCar's IP address."})
        try:
            attrs["qcar_ip"] = clean_qcar_ip(ip)
        except ValueError as e:
            raise serializers.ValidationError({"qcar_ip": str(e)})

        try:
            attrs["qcar_username"] = clean_qcar_username(
                attrs.get("qcar_username", instance.qcar_username if instance else "")
            )
        except ValueError as e:
            raise serializers.ValidationError({"qcar_username": str(e)})

        if password:
            attrs["qcar_password_enc"] = encrypt_password(password)
        elif not (instance and instance.qcar_password_enc) and not was_qcar:
            # A workspace that was already a QCar one before logins were stored
            # per workspace may keep using the server-wide fallback login.
            raise serializers.ValidationError({"qcar_password": "Enter the QCar's SSH password."})
        return attrs


class FileTreeSerializer(serializers.Serializer):
    """Serializer for file tree structure"""
    name = serializers.CharField()
    path = serializers.CharField()
    type = serializers.ChoiceField(choices=["file", "directory"])
    children = serializers.ListField(required=False, allow_null=True)
    unsaved = serializers.BooleanField(required=False, default=False)


class CustomMeshSerializer(serializers.ModelSerializer):
    """Serializer for custom mesh files"""
    file_path = serializers.ReadOnlyField()

    class Meta:
        model = CustomMesh
        fields = [
            'id',
            'name',
            'file',
            'file_path',
            'file_size',
            'file_type',
            'created_at',
        ]
        read_only_fields = ['id', 'file_size', 'file_type', 'created_at']
