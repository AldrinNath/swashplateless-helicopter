"""Tabs shown in the GUI, in order. Add a new tab by writing a Panel subclass and listing it here."""

from .hover import HoverPanel
from .imu import ImuPanel
from .indicators import IndicatorsPanel
from .motors import MotorsPanel
from .overview import OverviewPanel
from .params import ParamsPanel
from .rc import RcPanel
from .sdlog import SdPanel
from .yaw import YawPanel
from .yawmodel import YawModelPanel
from .cyclic import CyclicPanel
from .flight import FlightPanel
from .flow import FlowPanel
from .althold import AltHoldPanel

PANELS = [OverviewPanel, ImuPanel, RcPanel, MotorsPanel, YawPanel, YawModelPanel, CyclicPanel, FlightPanel, FlowPanel,
          AltHoldPanel, IndicatorsPanel, SdPanel, HoverPanel, ParamsPanel]
