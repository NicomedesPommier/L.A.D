"""Core views for utility endpoints."""
from django.http import JsonResponse
from django.db import connection
from rest_framework.decorators import api_view, permission_classes
from rest_framework.permissions import IsAuthenticated
from rest_framework.response import Response
from .ip_config import load_network_config


@api_view(["GET"])
@permission_classes([IsAuthenticated])
def network_config_view(request):
    """Return network configuration (authenticated; it never carries a robot's address).

    `qcar_workspaces` tells the client whether this user may create a workspace
    connected to a physical QCar (QCAR_WORKSPACES policy).
    """
    from workspace.qcar import user_may_use_qcar
    cfg = load_network_config().as_dict()
    cfg["qcar_workspaces"] = user_may_use_qcar(request.user)
    return Response(cfg)


def health_check_view(request):
    """Health check endpoint for Kubernetes probes."""
    try:
        # Check database connectivity
        with connection.cursor() as cursor:
            cursor.execute("SELECT 1")

        return JsonResponse({
            "status": "healthy",
            "database": "connected"
        })
    except Exception as e:
        return JsonResponse({
            "status": "unhealthy",
            "error": str(e)
        }, status=503)
