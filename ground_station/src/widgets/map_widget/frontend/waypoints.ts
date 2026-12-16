import type { Icon, Map as LeafletMap } from "leaflet";
import { MarkerManager } from "./marker";
import type { LatLngTuple } from "./types";

export class WaypointManager extends MarkerManager {
    static readonly defaultColor = "blue";
    static readonly focusedColor = "violet";
    readonly waypoints = this.points;
    focusedWaypoint: string | null = null;

    constructor(
        map: LeafletMap,
        getIcon: (color: string) => Icon,
        private readonly syncWaypoints: (waypoints: LatLngTuple[]) => Promise<void>
    ) {
        super(map, getIcon);
    }

    add(lat: number, lon: number, color?: string): void {
        this.addPoint(lat, lon, color ?? WaypointManager.defaultColor);
    }

    remove(index: number): void {
        this.removePoint(index);
    }

    pop(index: number): LatLngTuple | null {
        return this.popPoint(index);
    }

    getColor(lat: number, lon: number): string | undefined {
        return this.markerColors.get(this.makeKey(lat, lon));
    }

    clear(): void {
        this.clearPoints();
    }

    changeColor(color: string): void {
        this.recolorPoints(color);
    }

    unfocus(): void {
        if (!this.focusedWaypoint) {
            return;
        }
        const key = this.focusedWaypoint;
        const waypointMarker = this.markers.get(key);
        const storedColor = this.markerColors.get(key) ?? WaypointManager.defaultColor;

        if (waypointMarker) {
            waypointMarker.setIcon(this.getIcon(storedColor));
        }

        this.focusedWaypoint = null;
    }

    focus(lat: number, lon: number): void {
        const key = this.makeKey(lat, lon);
        const waypointMarker = this.markers.get(key);

        if (!waypointMarker) {
            return;
        }

        if (this.focusedWaypoint && this.focusedWaypoint !== key) {
            const previousKey = this.focusedWaypoint;
            const previousMarker = this.markers.get(previousKey);
            const previousColor = this.markerColors.get(previousKey) ?? WaypointManager.defaultColor;
            if (previousMarker) {
                previousMarker.setIcon(this.getIcon(previousColor));
            }
        }

        this.focusedWaypoint = key;
        waypointMarker.setIcon(this.getIcon(WaypointManager.focusedColor));
    }

    protected override getDisplayColor(key: string, storedColor: string): string {
        if (this.focusedWaypoint === key) {
            return WaypointManager.focusedColor;
        }
        return storedColor;
    }

    protected override afterPointRemoved(key: string): void {
        if (this.focusedWaypoint === key) {
            this.focusedWaypoint = null;
        }
    }

    protected override afterClear(): void {
        this.focusedWaypoint = null;
    }

    private syncTimeout: ReturnType<typeof setTimeout> | undefined;

    protected override afterChange(): void {
        if (this.syncTimeout !== undefined) {
            clearTimeout(this.syncTimeout);
        }

        this.syncTimeout = setTimeout(() => {
            this.syncTimeout = undefined;
            void this.syncWaypoints(this.waypoints);
        }, 50);
    }
}
