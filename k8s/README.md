# AutoPulse Kubernetes manifests

These manifests describe how AutoPulse would run on a cluster. They are
illustrative. Nothing here is deployed anywhere and the image references point at
local tags you would build and push yourself.

## What is here

- 00-namespace.yaml   the autopulse namespace that holds everything
- 10-configmap.yaml   the DBC path and the service wiring the backend reads
- 20-gateway.yaml     gateway deployment and service
- 30-backend.yaml     backend deployment, service, disruption budget, autoscaler
- 40-dashboard.yaml   dashboard deployment and service
- 50-simulator.yaml   simulator deployment
- kustomization.yaml  bundles the files above

## Apply

The simplest path uses kustomize, which is built into kubectl.

```
kubectl apply -k k8s
```

If you prefer plain manifests, apply them in the numbered order so the namespace
and config exist before the workloads that reference them.

```
kubectl apply -f k8s/00-namespace.yaml
kubectl apply -f k8s/10-configmap.yaml
kubectl apply -f k8s/20-gateway.yaml
kubectl apply -f k8s/30-backend.yaml
kubectl apply -f k8s/40-dashboard.yaml
kubectl apply -f k8s/50-simulator.yaml
```

## Notes on the security posture

Every workload runs as a non root user with a read only root filesystem, drops
all Linux capabilities, and forbids privilege escalation. The dashboard and the
backend mount a small emptyDir at /tmp because they write scratch files there
while the rest of the filesystem stays read only.

## Probes

The gateway and the backend expose real health endpoints, so their probes hit
/healthz on 9090 and /api/health on 8000. The simulator has no HTTP surface, so
its liveness probe checks that the process is still running.

## Requirements you must supply

The autoscaler on the backend reads pod cpu, which needs the metrics server
installed in the cluster. Build and load the four images with the tags used here
before you apply, or edit the image fields to point at your registry.
