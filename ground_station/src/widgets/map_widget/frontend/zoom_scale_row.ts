import { Control, control, DomEvent, DomUtil, type Map as LeafletMap } from "leaflet";

/**
 * Leaflet control that places the compass, scale bar, and zoom buttons in a
 * single horizontal row.
 *
 * Leaflet stacks every control in a corner vertically, so there is no built-in
 * way to put them side by side. This control adds them to the map and moves
 * their containers into its own row element.
 */
export class ZoomScaleRowControl extends Control {
    private readonly zoomControl = control.zoom();
    private readonly scaleControl = control.scale();

    constructor(private readonly compassControl: Control) {
        super({ position: "bottomright" });
    }

    override onAdd(map: LeafletMap): HTMLElement {
        const row = DomUtil.create("div", "zoom-scale-row");

        // keep clicks and wheel events on the row from reaching the map
        DomEvent.disableClickPropagation(row);
        DomEvent.disableScrollPropagation(row);

        this.compassControl.addTo(map);
        this.zoomControl.addTo(map);
        this.scaleControl.addTo(map);

        const compassContainer = this.compassControl.getContainer();
        // Keep the compass, scale, and zoom controls in that order.
        const scaleContainer = this.scaleControl.getContainer();
        const zoomContainer = this.zoomControl.getContainer();
        if (compassContainer !== undefined) {
            row.append(compassContainer);
        }
        if (scaleContainer !== undefined) {
            row.append(scaleContainer);
        }
        if (zoomContainer !== undefined) {
            row.append(zoomContainer);
        }

        return row;
    }

    override onRemove(_map: LeafletMap): void {
        this.compassControl.remove();
        this.zoomControl.remove();
        this.scaleControl.remove();
    }
}
