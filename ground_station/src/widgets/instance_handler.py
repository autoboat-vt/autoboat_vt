from __future__ import annotations

import random
import time
from collections import deque
from collections.abc import Callable
from datetime import datetime, timezone
from enum import auto
from typing import Any
from urllib.parse import urljoin

from requests.exceptions import RequestException
from strenum import StrEnum

from qtpy.QtCore import Qt, Slot
from qtpy.QtWidgets import (
    QComboBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from utils import constants, misc
from utils.console_logger import get_logger
from utils.thread_classes import InstanceManagerThreadRouter

logger = get_logger(__name__)


class InstanceInfo:
    """
    A class to represent instance information.

    Parameters
    ----------
    data
        A dictionary containing instance information with the following keys:
        - ``instance_id``: The unique identifier for the instance.
        - ``instance_identifier``: A human-readable name for the instance.
        - ``user``: The user associated with the instance.
        - ``created_at``: The timestamp when the instance was created (ISO format).
        - ``updated_at``: The timestamp when the instance was last updated (ISO format).

    Raises
    ------
    :class:`ValueError`
        If the ``data`` dictionary does not contain the required fields or if they are of incorrect types.
    """

    __slots__ = (
        "_created_at",
        "_instance_id",
        "_instance_identifier",
        "_updated_at",
        "_user",
    )

    def __init__(self, data: dict[str, Any]) -> None:
        try:
            self._instance_id = int(data["instance_id"])
            self._instance_identifier = str(data["instance_identifier"])
            self._user = str(data["user"])
            self._created_at = self._utc_to_local(datetime.fromisoformat(data["created_at"]))
            self._updated_at = self._utc_to_local(datetime.fromisoformat(data["updated_at"]))

        except Exception as e:
            raise ValueError("Invalid instance_info data!") from e

    def __str__(self) -> str:
        """Return a string representation of the :class:`InstanceInfo` object."""

        return (
            f"InstanceInfo(instance_id={self._instance_id}, "
            f"instance_identifier={self._instance_identifier}, user={self._user}, "
            f"created_at={self._created_at}, updated_at={self._updated_at})"
        )

    @property
    def instance_id(self) -> int:
        """The unique identifier for the instance."""

        return self._instance_id

    @property
    def instance_identifier(self) -> str:
        """A human-readable name for the instance."""

        return self._instance_identifier

    @property
    def user(self) -> str:
        """The user associated with the instance."""

        return self._user

    @property
    def created_at(self) -> datetime:
        """The timestamp when the instance was created (local timezone)."""

        return self._created_at

    @property
    def updated_at(self) -> datetime:
        """The timestamp when the instance was last updated (local timezone)."""

        return self._updated_at

    def as_dict(self) -> dict[str, Any]:
        """
        Return the instance information as a dictionary.

        Returns
        -------
        `dict[str, Any]`
            A dictionary containing the instance information.
        """

        return {
            "instance_id": self._instance_id,
            "instance_identifier": self._instance_identifier,
            "user": self._user,
            "created_at": self._created_at,
            "updated_at": self._updated_at,
        }

    @staticmethod
    def _utc_to_local(utc_dt: datetime) -> datetime:
        """
        Convert a UTC datetime to local timezone.

        Parameters
        ----------
        utc_dt
            The UTC datetime to convert.

        Returns
        -------
        :class:`datetime`
            The converted local datetime.
        """

        if utc_dt.tzinfo is None:
            utc_dt = utc_dt.replace(tzinfo=timezone.utc)

        return utc_dt.astimezone()


class InstanceHandler(QWidget):
    """
    This widget is responsible for providing a interface that allows users to <br>
    select a instance of the simulation to connect to. Additionally, this interface <br>
    will allow users to manage instances that are no longer running but still available.

    Inherits
    --------
    :class:`QWidget`
    """

    class SortBy(StrEnum):
        """
        Enum representing the options for sorting instances.

        Options
        ----------
        TIME_SINCE_UPDATED
            Sort by time since last update.
        USER_ALPHABETICAL
            Sort by user in alphabetical order.
        INSTANCE_ID
            Sort by instance ID.
        INSTANCE_NAME
            Sort by instance name.
        CREATED_AT
            Sort by creation timestamp.
        RANDOM_SORT
            Sort randomly.
        NO_SORT
            No sorting applied.

        Inherits
        --------
        :class:`StrEnum`
        """

        TIME_SINCE_UPDATED = auto()
        USER_ALPHABETICAL = auto()
        INSTANCE_ID = auto()
        INSTANCE_NAME = auto()
        CREATED_AT = auto()
        RANDOM_SORT = auto()
        NO_SORT = auto()

    def __init__(self) -> None:
        super().__init__()

        self.timer = misc.copy_qtimer(constants.ONE_SECOND_TIMER)
        self.widgets_by_id: dict[int, InstanceWidget] = {}
        self._ordered_widgets: list[InstanceWidget] = []
        self._active_instance_id: int | None = None

        self.sort_by: InstanceHandler.SortBy = InstanceHandler.SortBy.TIME_SINCE_UPDATED
        self.on_sort_by_changed(self.sort_by.name)

        # this widget must always be either disconnected or in sync with the telemetry server
        # the user should not be allowed to connect to an instance that no longer exists on the server
        # therefore, we keep a history of the connection status to detect reconnections
        # this is not needed for other widgets that fetch data from the telemetry server
        # because they can simply show an error message if the server is unreachable
        # and they do not need to change any state based on connection status
        self.connection_history: deque[constants.TelemetryStatus] = deque(maxlen=2)

        self.current_search_text: str = ""

        self.main_layout = QGridLayout()
        self.setLayout(self.main_layout)

        self.instances_container = QWidget()
        self.instances_layout = QVBoxLayout()

        self.instances_layout.setAlignment(Qt.AlignTop)
        self.instances_container.setLayout(self.instances_layout)

        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setWidget(self.instances_container)

        self.searchbar = QLineEdit()
        self.searchbar.setClearButtonEnabled(True)
        self.searchbar.setPlaceholderText("Search instances...")
        self.searchbar.textChanged.connect(self.filter_instances)

        sort_layout = QHBoxLayout()
        sort_layout.setContentsMargins(0, 0, 0, 0)
        sort_layout.setSpacing(5)

        self.sort_label = QLabel("Sort by:")
        self.sort_by_dropdown = QComboBox()
        self.sort_label.setBuddy(self.sort_by_dropdown)
        self.sort_by_dropdown.addItems([option.name for option in InstanceHandler.SortBy])
        self.sort_by_dropdown.setCurrentText(self.sort_by.name)
        self.sort_by_dropdown.currentTextChanged.connect(self.on_sort_by_changed)

        sort_layout.addWidget(self.sort_label)
        sort_layout.addWidget(self.sort_by_dropdown)
        sort_layout.addStretch()

        # status label to show search results and connection status
        self.status_label = QLabel()
        self.status_label.setStyleSheet("color: #D3D3D3; font-size: 12pt;")
        self.status_label.setAlignment(Qt.AlignCenter)
        self.update_status_label()

        self.button_groupbox = QGroupBox()
        self.button_layout = QHBoxLayout()

        self.delete_all_button = misc.pushbutton_maker(
            "Delete All Instances",
            self.delete_all_instances,
            constants.ICONS.delete,
            max_width=constants.WINDOW_BOX.width() // 2,
        )
        self.create_instance_button = misc.pushbutton_maker(
            "Create New Instance",
            self.create_new_instance,
            constants.ICONS.add,
            max_width=constants.WINDOW_BOX.width() // 2,
        )

        self.button_layout.addWidget(self.delete_all_button)
        self.button_layout.addWidget(self.create_instance_button)
        self.button_groupbox.setLayout(self.button_layout)

        self.main_layout.addLayout(sort_layout, 0, 0)
        self.main_layout.addWidget(self.searchbar, 2, 0)
        self.main_layout.addWidget(self.status_label, 3, 0)
        self.main_layout.addWidget(self.scroll, 4, 0)
        self.main_layout.addWidget(self.button_groupbox, 5, 0)

        self.instance_fetcher = InstanceManagerThreadRouter.InstanceFetcherThread()
        self.timer.timeout.connect(self.update_instances_starter)
        self.instance_fetcher.response.connect(self.update_instances)
        self.timer.start()

    @Slot()
    def update_instances_starter(self) -> None:
        """Start the instance fetcher thread."""

        if not self.instance_fetcher.isRunning():
            self.instance_fetcher.start()

    @Slot(tuple)
    def update_instances(self, request_result: tuple[list[dict], constants.TelemetryStatus]) -> None:
        """
        Update the instance widgets based on the fetched instances.

        Parameters
        ----------
        request_result
            A tuple containing:
                - a list of instance information dictionaries,
                - a :class:`TelemetryStatus` enum value indicating the status of the request.
        """

        instances, telemetry_status = request_result

        self.connection_history.append(telemetry_status)
        # double check connection if we just reconnected to avoid false positives
        if (
            self.connection_history[-1] is constants.TelemetryStatus.SUCCESS
            and self.connection_history[0] is constants.TelemetryStatus.FAILURE
        ):
            try:
                available_ids = constants.REQ_SESSION.get(misc.get_route("get_all_ids")).json()

                if (
                    isinstance(available_ids, list)
                    and len(available_ids) > 0
                    and all(isinstance(instance_id, int) for instance_id in available_ids)
                ):
                    previous_instance_id = constants.SM.read_int("telemetry_server_instance_id")
                    if previous_instance_id in available_ids:
                        logger.info(
                            "Found instance with matching ID on server when attempting to reconnect. "
                            "Checking username to confirm match..."
                        )
                        instance_user = constants.REQ_SESSION.get(
                            urljoin(
                                misc.get_route("get_user_from_id"),
                                str(previous_instance_id),
                            )
                        ).json()

                        if instance_user == constants.SM.read_str("telemetry_server_instance_user"):
                            logger.info("Username also matches, reconnect successful.")
                            constants.SM.write_many(
                                {
                                    "telemetry_server_instance_id": previous_instance_id,
                                    "has_telemetry_server_instance_changed": False,
                                }
                            )

                        else:
                            logger.warning(
                                "Username does not match, possible instance ID reuse. Connecting to a new instance instead."
                            )

                    else:
                        new_instance_id: int = random.choice(available_ids)
                        constants.SM.write_many(
                            {
                                "telemetry_server_instance_id": new_instance_id,
                                "has_telemetry_server_instance_changed": True,
                            }
                        )
                        logger.info(
                            "Cannot find instance with matching ID on server when attempting to reconnect. "
                            f"Connected to instance with ID #{new_instance_id} instead."
                        )

                else:
                    logger.info(
                        "Cannot find any instances on server when attempting to reconnect. Creating an instance to connect to."
                    )
                    new_instance_id = constants.REQ_SESSION.get(misc.get_route("create_instance")).json()
                    constants.SM.write_many(
                        {
                            "telemetry_server_instance_id": new_instance_id,
                            "has_telemetry_server_instance_changed": True,
                        }
                    )

            except RequestException:
                self.connection_history.append(constants.TelemetryStatus.FAILURE)
                return

        self.instances_container.setUpdatesEnabled(False)

        # region update and create new instance widgets
        # note that new_ids is not necessarily a superset of existing_ids
        existing_ids = set(self.widgets_by_id.keys())
        new_ids: set[int] = {instance["instance_id"] for instance in instances}

        # how this works:
        # a = {1, 2, 3, 4, 5}
        # b = {2, 3, 4, 5, 6}
        # a - b = {1} and b - a = {6}
        deprecated_ids = existing_ids - new_ids
        not_deprecated_ids = list(new_ids - deprecated_ids)

        for instance_id in deprecated_ids:
            widget = self.widgets_by_id.pop(instance_id)
            self.instances_layout.removeWidget(widget)
            widget.deleteLater()

            if instance_id == constants.SM.read_int("telemetry_server_instance_id"):
                if len(not_deprecated_ids) >= 1:
                    constants.SM.write_many(
                        {
                            "telemetry_server_instance_id": random.choice(not_deprecated_ids),
                            "has_telemetry_server_instance_changed": True,
                        }
                    )
                    logger.warning(
                        f"The instance you were connected to, #{instance_id}, has been removed. "
                        f"You have been connected to instance "
                        f"#{constants.SM.read_int('telemetry_server_instance_id')} instead. "
                        "Please select a different instance if needed."
                    )

                else:
                    try:
                        new_instance_id: int = constants.REQ_SESSION.get(misc.get_route("create_instance")).json()
                        constants.SM.write_many(
                            {
                                "telemetry_server_instance_id": new_instance_id,
                                "has_telemetry_server_instance_changed": True,
                            }
                        )
                        logger.warning(
                            f"The instance you were connected to, #{instance_id}, has been removed. "
                            f"A new instance has been created with ID #{new_instance_id} and you have been connected to it."
                        )

                    except RequestException as e:
                        logger.error(f"Failed to create a new instance, Error: {e}")

        for instance in instances:
            try:
                instance_info = InstanceInfo(instance)

            except ValueError as e:
                logger.warning(f"Skipping invalid instance data: {e}")
                continue
            # checking if we have seen this instance before
            widget = self.widgets_by_id.get(instance_info.instance_id)
            if widget:
                widget.updated_at = instance_info.updated_at
                updated_at_text = instance_info.updated_at.strftime("%Y-%m-%d %I:%M:%S %p")
                if widget.updated_at_label.text() != updated_at_text:
                    widget.updated_at_label.setText(updated_at_text)

                if widget.instance_identifier != instance_info.instance_identifier:
                    widget.instance_name_edit.setText(instance_info.instance_identifier)

            else:
                try:
                    self.widgets_by_id[instance_info.instance_id] = InstanceWidget(instance_info)

                except ValueError as e:
                    logger.warning(f"Skipping invalid instance data: {e}")

        active_instance_id = constants.SM.read_int("telemetry_server_instance_id")
        ordered_widgets = sorted(self.widgets_by_id.values(), key=self.sort_key)

        if ordered_widgets != self._ordered_widgets or active_instance_id != self._active_instance_id:
            for widget in ordered_widgets:
                self.instances_layout.addWidget(widget)

                if widget.instance_id == active_instance_id:
                    widget.setStyleSheet(InstanceWidget.activated_style_sheet)
                else:
                    widget.setStyleSheet(InstanceWidget.style_sheet)

            self._ordered_widgets = ordered_widgets
            self._active_instance_id = active_instance_id

        if self.current_search_text:
            self.filter_instances(self.current_search_text)
        else:
            self.update_status_label()

        self.instances_container.setUpdatesEnabled(True)
        self.instances_container.update()

    @Slot()
    def create_new_instance(self) -> None:
        """Create a new instance on the telemetry server."""

        try:
            new_instance_id: int = constants.REQ_SESSION.get(misc.get_route("create_instance")).json()

            instance_info = InstanceInfo(
                constants.REQ_SESSION.get(urljoin(misc.get_route("get_instance_info"), str(new_instance_id))).json()
            )

            new_widget = InstanceWidget(instance_info)
            self.instances_layout.addWidget(new_widget)
            self.widgets_by_id[new_instance_id] = new_widget
            logger.info(f"Created new instance with ID #{new_instance_id}.")

        except RequestException as e:
            logger.error(f"Failed to create a new instance: {e}")

        except ValueError as e:
            logger.error(f"Failed to create instance widget: {e}")

    @Slot()
    def delete_all_instances(self) -> None:
        """Delete all instances from the telemetry server."""

        try:
            constants.REQ_SESSION.delete(misc.get_route("delete_all_instances"))
            alert_message = "All instances deleted successfully."

            if constants.SM.read_int("telemetry_server_instance_id") != constants.TELEMETRY_SERVER_INSTANCE_ID_INITIAL_VALUE:
                new_instance_id: int = constants.REQ_SESSION.get(misc.get_route("create_instance")).json()

                alert_message = f"All instances deleted. New instance created with ID #{new_instance_id}."
                constants.SM.write_many(
                    {
                        "telemetry_server_instance_id": new_instance_id,
                        "has_telemetry_server_instance_changed": True,
                    }
                )

            logger.info(f"{alert_message}")

        except RequestException as e:
            logger.error(f"Failed to delete all instances: {e}")

    @Slot(str)
    def filter_instances(self, text: str) -> None:
        """
        Filter the displayed instances based on the search text.

        Parameters
        ----------
        text
            The text to filter instances by.
        """

        self.current_search_text = text

        for widget in self.widgets_by_id.values():
            if text.lower() in widget.instance_identifier.lower():
                widget.show()
            else:
                widget.hide()

        self.update_status_label()

    @Slot(str)
    def on_sort_by_changed(self, sort_method: str) -> None:
        """
        Handle the sort by dropdown change event.

        Parameters
        ----------
        sort_method
            The selected sort method.
        """

        try:
            self.sort_by = InstanceHandler.SortBy(sort_method)

            if self.sort_by == InstanceHandler.SortBy.TIME_SINCE_UPDATED:
                self.sort_key: Callable[[InstanceWidget], float] = lambda w: (
                    (datetime.now().astimezone() - w.updated_at).total_seconds()
                    if (w.updated_at - w.created_at).total_seconds() > 1.0
                    else float("inf")
                )

            elif self.sort_by == InstanceHandler.SortBy.USER_ALPHABETICAL:
                self.sort_key: Callable[[InstanceWidget], str] = lambda w: w.user.lower()

            elif self.sort_by == InstanceHandler.SortBy.INSTANCE_ID:
                self.sort_key: Callable[[InstanceWidget], int] = lambda w: w.instance_id

            elif self.sort_by == InstanceHandler.SortBy.INSTANCE_NAME:
                self.sort_key: Callable[[InstanceWidget], str] = lambda w: w.instance_identifier.lower()

            elif self.sort_by == InstanceHandler.SortBy.CREATED_AT:
                self.sort_key: Callable[[InstanceWidget], datetime] = lambda w: w.created_at

            elif self.sort_by == InstanceHandler.SortBy.RANDOM_SORT:
                self.sort_key: Callable[[InstanceWidget], float] = lambda _: random.random()

            elif self.sort_by == InstanceHandler.SortBy.NO_SORT:
                self.sort_key: Callable[[InstanceWidget], int] = lambda _: 0

            logger.info(f"Instances sorted by {sort_method}.")

        except ValueError:
            logger.error(f"Unknown sort method selected: {sort_method}. Current sort method remains unchanged.")

    def update_status_label(self) -> None:
        """Update the status label with current connection status and instance count."""

        instance_count = len(self.widgets_by_id)

        if constants.SM.read_int("telemetry_server_instance_id") == constants.TELEMETRY_SERVER_INSTANCE_ID_INITIAL_VALUE:
            status_prefix = "NOT CONNECTED - Please select an instance | "

        else:
            instance_id = constants.SM.read_int("telemetry_server_instance_id")
            connected_widget = self.widgets_by_id.get(instance_id)

            if connected_widget:
                status_prefix = f"✓ Connected to: {connected_widget.instance_identifier} (ID: {instance_id}) | "

            else:
                status_prefix = f"Could not find connected instance (ID: {instance_id}) - Please select a different instance | "

        if self.current_search_text:
            visible_count = sum(widget.isVisible() for widget in self.widgets_by_id.values())
            self.status_label.setText(f"{status_prefix}{visible_count} instances found matching '{self.current_search_text}'")

        else:
            self.status_label.setText(f"{status_prefix}{instance_count} instances found")


class InstanceWidget(QFrame):
    """
    This widget is responsible for displaying the information of a single instance <br>
    and providing controls to connect or disconnect from it.

    Parameters
    ----------
    instance_info
        An :class:`InstanceInfo` object containing the instance's information.

    Attributes
    ----------
    style_sheet
        The default style sheet for the widget.
    activated_style_sheet
        The style sheet for the widget when it is the active instance.

    Inherits
    --------
    :class:`QFrame`
    """

    style_sheet = """
            QFrame { background-color: #2E2E2E; border-radius: 0px; border: 1px solid #444; }
            QLabel { color: white; font-size: 12pt; }
            QLineEdit { background-color: #3E3E3E; color: white; border: 1px solid #555; border-radius: 3px; padding: 5px; }
            QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 6px 12px; border-radius: 5px; }
            QPushButton:hover { background-color: #45A049; }
            QPushButton#deleteButton { background-color: #F44336; }
            QPushButton#deleteButton:hover { background-color: #D32F2F; }
            """

    activated_style_sheet = """
            QFrame { background-color: #2E2E2E; border-radius: 0px; border: 1px solid #999; }
            QLabel { color: white; font-size: 12pt; }
            QLineEdit { background-color: #3E3E3E; color: white; border: 1px solid #555; border-radius: 3px; padding: 5px; }
            QPushButton { background-color: #4CAF50; color: white; font-weight: bold; padding: 6px 12px; border-radius: 5px; }
            QPushButton:hover { background-color: #45A049; }
            QPushButton#deleteButton { background-color: #F44336; }
            QPushButton#deleteButton:hover { background-color: #D32F2F; }
        """

    connect_button_stylesheet = """
            QPushButton {
                background-color: #4CAF50;  /* green */
                color: white;
                font-weight: bold;
                padding: 6px 12px;
                border-radius: 5px;
            }
            QPushButton:hover {
                background-color: #45A049;
            }
        """

    delete_button_stylesheet = """
            QPushButton#deleteButton {
                background-color: #F44336;  /* red */
                color: white;
                font-weight: bold;
                padding: 6px 12px;
                border-radius: 5px;
            }
            QPushButton#deleteButton:hover {
                background-color: #D32F2F;
            }
        """

    def __init__(self, instance_info: InstanceInfo) -> None:
        super().__init__()

        self.instance_id = instance_info.instance_id
        self.instance_identifier = instance_info.instance_identifier
        self.user = instance_info.user
        self.created_at = instance_info.created_at
        self.updated_at = instance_info.updated_at

        self.main_layout = QHBoxLayout()
        self.main_layout.setContentsMargins(10, 10, 10, 10)

        # region setup widget style
        self.setFrameShape(QFrame.StyledPanel)
        self.setFrameShadow(QFrame.Raised)
        self.setStyleSheet(InstanceWidget.style_sheet)

        self.form_layout = QFormLayout()
        self.instance_name_edit = QLineEdit(self.instance_identifier)
        self.instance_name_edit.editingFinished.connect(self.on_instance_name_changed)
        self.user_label = QLabel(self.user)
        self.instance_id_label = QLabel(str(self.instance_id))
        self.created_at_label = QLabel(self.created_at.strftime("%Y-%m-%d %I:%M:%S %p"))
        self.updated_at_label = QLabel(self.updated_at.strftime("%Y-%m-%d %I:%M:%S %p"))

        self.form_layout.addRow("Instance Name", self.instance_name_edit)
        self.form_layout.addRow("User", self.user_label)
        self.form_layout.addRow("Instance ID", self.instance_id_label)
        self.form_layout.addRow("Created At", self.created_at_label)
        self.form_layout.addRow("Updated At", self.updated_at_label)
        # endregion setup widget style

        # region buttons
        self.button_layout = QVBoxLayout()

        self.connect_button = misc.pushbutton_maker(
            "Connect",
            self.on_connect_clicked,
            constants.ICONS.connect,
            style_sheet=InstanceWidget.connect_button_stylesheet,
        )

        self.delete_button = misc.pushbutton_maker(
            "Delete",
            self.on_delete_clicked,
            constants.ICONS.delete,
            style_sheet=InstanceWidget.delete_button_stylesheet,
        )
        self.delete_button.setObjectName("deleteButton")

        self.button_layout.addWidget(self.connect_button)
        self.button_layout.addWidget(self.delete_button)
        # endregion buttons

        self.main_layout.addLayout(self.form_layout)
        self.main_layout.addLayout(self.button_layout)
        self.setLayout(self.main_layout)

    @Slot()
    def on_instance_name_changed(self) -> None:
        """Handle the instance name change event."""

        new_name = self.instance_name_edit.text().strip()

        if new_name not in {"", self.instance_identifier}:
            try:
                constants.REQ_SESSION.post(urljoin(misc.get_route("set_instance_name"), f"{self.instance_id}/{new_name}"))
                self.instance_identifier = new_name
                logger.info(f"Instance #{self.instance_id} name updated to {self.instance_identifier}.")

            except RequestException as e:
                logger.error(f"Failed to update identifier for instance #{self.instance_id}: {e}")

        else:
            self.instance_name_edit.setText(self.instance_identifier)
            logger.info("Reverted instance name change as it was empty or unchanged.")

    @Slot()
    def on_connect_clicked(self) -> None:
        """Handle the connect button click event."""

        if self.instance_id == constants.SM.read_int("telemetry_server_instance_id"):
            logger.info("Already connected to this instance.")

        else:
            try:
                constants.REQ_SESSION.get(urljoin(misc.get_route("get_instance_info"), str(self.instance_id)))

                constants.SM.write_many(
                    {
                        "telemetry_server_instance_id": self.instance_id,
                        "has_telemetry_server_instance_changed": True,
                        "start_time": time.time(),
                    }
                )
                logger.info(f"Connected to instance #{self.instance_id} ({self.instance_identifier}).")

            except RequestException as e:
                logger.error(f"Failed to connect to instance #{self.instance_id}: {e}")

    @Slot()
    def on_delete_clicked(self) -> None:
        """Handle the delete button click event."""

        if self.instance_id == constants.SM.read_int("telemetry_server_instance_id"):
            try:
                new_instance_id: int = constants.REQ_SESSION.get(misc.get_route("create_instance")).json()
                constants.SM.write_many(
                    {
                        "telemetry_server_instance_id": new_instance_id,
                        "has_telemetry_server_instance_changed": True,
                    }
                )

                constants.REQ_SESSION.delete(urljoin(misc.get_route("delete_instance"), str(self.instance_id)))

                logger.info(
                    f"Instance #{self.instance_id} deleted and new instance created with ID "
                    f"#{constants.SM.read_int('telemetry_server_instance_id')}."
                )

            except RequestException as e:
                logger.error(f"Failed to delete instance #{self.instance_id}: {e}")

        else:
            try:
                constants.REQ_SESSION.delete(urljoin(misc.get_route("delete_instance"), str(self.instance_id)))
                logger.info(f"Instance #{self.instance_id} deleted successfully.")

            except RequestException as e:
                logger.error(f"Failed to delete instance #{self.instance_id}: {e}")
