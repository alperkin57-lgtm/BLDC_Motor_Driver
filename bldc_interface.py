"""
BLDC Motor Telemetry Dashboard
Real-time monitoring interface for STM32F103 BLDC motor controller
with CSV Data Logging
"""

import customtkinter as ctk
import serial
import serial.tools.list_ports
import threading
import struct
import csv
import os
from datetime import datetime
from collections import deque

# CustomTkinter Theme Configuration
ctk.set_appearance_mode("dark")
ctk.set_default_color_theme("dark-blue")

class DataLogger:
    """Handles logging telemetry data to a CSV file"""
    def __init__(self):
        # Create a 'logs' directory if it doesn't exist
        if not os.path.exists('logs'):
            os.makedirs('logs')
            
        # Generate a unique filename based on the current time
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.filename = f"logs/motor_log_{timestamp}.csv"
        
        self.headers = [
            'Timestamp', 'Duty Cycle (%)', 'RPM', 'Hall State',
            'Voltage Main (V)', 'Voltage B (V)', 'Voltage C (V)',
            'Current Main (A)', 'Current A (A)', 'Current B (A)', 'Current C (A)'
        ]
        
        # Initialize the file and write headers
        with open(self.filename, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(self.headers)
            
    def log_data(self, data):
        """Appends a single row of data to the CSV"""
        # Get current PC time with microsecond precision
        current_time = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        
        row = [
            current_time,
            data['duty'],
            data['rpm'],
            data['state'],
            data['voltage_main'] / 100.0,
            data['voltage_b'] / 100.0,
            data['voltage_c'] / 100.0,
            data['current_main'] / 1000.0,
            data['current_a'] / 1000.0,
            data['current_b'] / 1000.0,
            data['current_c'] / 1000.0
        ]
        
        # Append to file
        with open(self.filename, mode='a', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(row)

class SerialReader(threading.Thread):
    """Handles serial communication in a separate thread"""
    def __init__(self, port, baudrate=115200):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.running = True
        self.serial_conn = None
        self.data_callback = None
        self.error_callback = None
        
    def run(self):
        try:
            self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1)
            while self.running:
                if self.serial_conn.in_waiting:
                    data = self.serial_conn.read(self.serial_conn.in_waiting)
                    if len(data) >= 20:  # MotorPacket size updated to 20 bytes (added a_c)
                        try:
                            # Unpack with lowercase 'h' for signed int16_t values automatically
                            # Format: H(2) B(1) H(2) B(1) h(2)*7 = 20 bytes
                            packet = struct.unpack('<HBHBhhhhhhh', data[:20])
                            if packet[0] == 0x55AA:  # Header check
                                if self.data_callback:
                                    self.data_callback({
                                        'duty': packet[1],
                                        'rpm': packet[2],
                                        'state': packet[3],
                                        'voltage_main': packet[4],
                                        'voltage_b': packet[5],
                                        'voltage_c': packet[6],
                                        'current_main': packet[7],
                                        'current_b': packet[8],
                                        'current_c': packet[9],
                                        'current_a': packet[10],
                                    })
                        except struct.error:
                            pass
        except serial.SerialException as e:
            if self.error_callback:
                self.error_callback(f"Serial Error: {str(e)}")
    
    def stop(self):
        self.running = False
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()


class GaugeWidget(ctk.CTkFrame):
    """Custom gauge widget for displaying metrics"""
    def __init__(self, parent, title, unit, min_val=0, max_val=100, decimals=2, **kwargs):
        super().__init__(parent, **kwargs)
        
        self.title = title
        self.unit = unit
        self.min_val = min_val
        self.max_val = max_val
        self.decimals = decimals # Ekranda virgülden sonra kaç basamak gösterileceği
        self.current_value = 0.0
        
        # Title
        self.title_label = ctk.CTkLabel(
            self, text=title, 
            font=("Helvetica", 11, "bold"),
            text_color="#E0E0E0"
        )
        self.title_label.pack(pady=(5, 2))
        
        # Value display
        self.value_label = ctk.CTkLabel(
            self, text="0.00" if decimals == 2 else "0.0", 
            font=("Courier New", 26, "bold"),
            text_color="#FF9500"
        )
        self.value_label.pack()
        
        # Unit label
        self.unit_label = ctk.CTkLabel(
            self, text=unit,
            font=("Helvetica", 10),
            text_color="#888888"
        )
        self.unit_label.pack()
        
        # Progress bar
        self.progress = ctk.CTkProgressBar(self, height=8, fg_color="#333333")
        self.progress.pack(fill="x", padx=15, pady=(10, 5))
        self.progress.set(0)
    
    def update_value(self, value):
        """Update gauge with new value format as float"""
        self.current_value = float(value)
        
        # Veriyi her zaman ondalıklı formda göster (Örn: 45.00 veya 1250.0)
        format_str = f"{{:.{self.decimals}f}}"
        self.value_label.configure(text=format_str.format(self.current_value))
        
        # Update progress bar
        if self.max_val - self.min_val > 0:
            normalized = (self.current_value - self.min_val) / (self.max_val - self.min_val)
            normalized = max(0, min(1, normalized))
            self.progress.set(normalized)


class HallStateIndicator(ctk.CTkFrame):
    """Visual Hall sensor state indicator"""
    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)
        
        self.title_label = ctk.CTkLabel(
            self, text="Hall State",
            font=("Helvetica", 11, "bold"),
            text_color="#E0E0E0"
        )
        self.title_label.pack(pady=(10, 15))
        
        # Create frame for Hall indicators
        hall_frame = ctk.CTkFrame(self, fg_color="transparent")
        hall_frame.pack(fill="x", padx=15)
        
        self.hall_indicators = {}
        for i, label in enumerate(['A', 'B', 'C']):
            frame = ctk.CTkFrame(hall_frame, corner_radius=8, fg_color="#1F1F1F", 
                               border_width=2, border_color="#333333")
            frame.pack(side="left", expand=True, fill="both", padx=5)
            
            lbl = ctk.CTkLabel(frame, text=label, font=("Helvetica", 12, "bold"),
                              text_color="#888888")
            lbl.pack(pady=(8, 4))
            
            val_lbl = ctk.CTkLabel(frame, text="0", font=("Courier New", 16, "bold"),
                                  text_color="#444444")
            val_lbl.pack(pady=(4, 8))
            
            self.hall_indicators[label] = {'frame': frame, 'label': val_lbl}
    
    def update_state(self, state):
        """Update Hall sensor state display"""
        # Extract individual bits
        hall_a = (state >> 0) & 1
        hall_b = (state >> 1) & 1
        hall_c = (state >> 2) & 1
        
        states = {'A': hall_a, 'B': hall_b, 'C': hall_c}
        
        for key, value in states.items():
            indicator = self.hall_indicators[key]
            indicator['label'].configure(text=str(value))
            
            # Change colors based on state
            if value == 1:
                indicator['frame'].configure(border_color="#FF9500", fg_color="#2A2415")
                indicator['label'].configure(text_color="#FF9500")
            else:
                indicator['frame'].configure(border_color="#333333", fg_color="#1F1F1F")
                indicator['label'].configure(text_color="#444444")


class MotorTelemetryDashboard(ctk.CTk):
    """Main application window"""
    def __init__(self):
        super().__init__()
        
        self.title("BLDC Motor Telemetry Dashboard")
        self.geometry("1000x1000")
        
        # Initialize Logger
        self.logger = DataLogger()
        
        # Initialize variables
        self.serial_reader = None
        self.data_history = {
            'rpm': deque(maxlen=100),
            'duty': deque(maxlen=100),
            'voltage_main': deque(maxlen=100),
        }
        
        # Configure grid
        self.grid_rowconfigure(0, weight=0)
        self.grid_rowconfigure(1, weight=1)
        self.grid_columnconfigure(0, weight=1)
        
        # Header
        self.create_header()
        
        # Main content
        self.create_main_content()
        
        # Status bar
        self.create_status_bar()
        
        # Update status to show logging is active
        self.update_status(f"Logging initialized: {self.logger.filename}")
    
    def create_header(self):
        """Create header with connection controls"""
        header = ctk.CTkFrame(self, fg_color="#1A1A1A", height=80)
        header.grid(row=0, column=0, sticky="ew", padx=0, pady=0)
        header.grid_propagate(False)
        
        # Title
        title = ctk.CTkLabel(
            header, text="⚙️ BLDC Motor Control",
            font=("Helvetica", 24, "bold"),
            text_color="#FF9500"
        )
        title.pack(side="left", padx=20, pady=20)
        
        # Connection frame
        conn_frame = ctk.CTkFrame(header, fg_color="transparent")
        conn_frame.pack(side="right", padx=20, pady=20)
        
        # COM port selector
        ctk.CTkLabel(conn_frame, text="COM Port:", text_color="#CCCCCC").pack(side="left", padx=(0, 10))
        
        self.com_var = ctk.StringVar()
        self.com_menu = ctk.CTkOptionMenu(
            conn_frame,
            values=self.get_available_ports(),
            variable=self.com_var,
            width=100,
            state="normal"
        )
        self.com_menu.pack(side="left", padx=5)
        
        # Connect button
        self.connect_btn = ctk.CTkButton(
            conn_frame,
            text="🔌 Connect",
            command=self.toggle_connection,
            width=120,
            height=35,
            font=("Helvetica", 11, "bold"),
            fg_color="#FF9500",
            hover_color="#FF7700",
            text_color="#000000"
        )
        self.connect_btn.pack(side="left", padx=5)
        
        # Status indicator
        self.status_dot = ctk.CTkLabel(
            conn_frame, text="●",
            font=("Helvetica", 16),
            text_color="#FF4444"
        )
        self.status_dot.pack(side="left", padx=(15, 0))
    
    def create_main_content(self):
        """Create main dashboard content"""
        main_frame = ctk.CTkFrame(self, fg_color="#0F0F0F")
        main_frame.grid(row=1, column=0, sticky="nsew", padx=10, pady=10)
        
        main_frame.grid_columnconfigure((0, 1, 2), weight=1)
        main_frame.grid_rowconfigure((0, 1), weight=1)
        
        # Left column - Motor metrics
        left_frame = ctk.CTkFrame(main_frame, fg_color="#1A1A1A", corner_radius=12)
        left_frame.grid(row=0, column=0, sticky="nsew", padx=5, pady=5)
        left_frame.grid_propagate(False)
        
        ctk.CTkLabel(left_frame, text="Motor Status", font=("Helvetica", 14, "bold"),
                    text_color="#FF9500").pack(pady=(15, 10), padx=15)
        
        self.rpm_gauge = GaugeWidget(left_frame, "RPM", "rev/min", 0, 5000, decimals=1, fg_color="#1A1A1A")
        self.rpm_gauge.pack(fill="both", expand=True, padx=10, pady=10)
        
        self.duty_gauge = GaugeWidget(left_frame, "Duty Cycle", "%", 0, 100, decimals=1, fg_color="#1A1A1A")
        self.duty_gauge.pack(fill="both", expand=True, padx=10, pady=10)
        
        # Middle column - Electrical metrics
        middle_frame = ctk.CTkFrame(main_frame, fg_color="#1A1A1A", corner_radius=12)
        middle_frame.grid(row=0, column=1, sticky="nsew", padx=5, pady=5)
        middle_frame.grid_propagate(False)
        
        ctk.CTkLabel(middle_frame, text="Voltages (V)", font=("Helvetica", 14, "bold"),
                    text_color="#FF9500").pack(pady=(15, 10), padx=15)
        
        # Voltage gauges for all three phases
        self.voltage_main_gauge = GaugeWidget(middle_frame, "Main", "V", 0, 48, decimals=2, fg_color="#1A1A1A")
        self.voltage_main_gauge.pack(fill="both", expand=True, padx=10, pady=5)
        
        self.voltage_b_gauge = GaugeWidget(middle_frame, "Phase B", "V", 0, 48, decimals=2, fg_color="#1A1A1A")
        self.voltage_b_gauge.pack(fill="both", expand=True, padx=10, pady=5)
        
        self.voltage_c_gauge = GaugeWidget(middle_frame, "Phase C", "V", 0, 48, decimals=2, fg_color="#1A1A1A")
        self.voltage_c_gauge.pack(fill="both", expand=True, padx=10, pady=5)
        
        # Right column - Hall sensors and currents
        right_frame = ctk.CTkFrame(main_frame, fg_color="#1A1A1A", corner_radius=12)
        right_frame.grid(row=0, column=2, sticky="nsew", padx=5, pady=5)
        right_frame.grid_propagate(False)
        
        # Hall state indicator
        self.hall_indicator = HallStateIndicator(right_frame, fg_color="#1A1A1A")
        self.hall_indicator.pack(fill="x", padx=15, pady=(15, 15))
        
        # Currents section
        ctk.CTkLabel(right_frame, text="Currents (A)", font=("Helvetica", 12, "bold"),
                    text_color="#FF9500").pack(pady=(5, 5), padx=15)
        
        # Current gauges for ALL phases (Main + 3 Motor Phases)
        self.current_main_gauge = GaugeWidget(right_frame, "Main", "A", -30, 30, decimals=2, fg_color="#1A1A1A")
        self.current_main_gauge.pack(fill="both", expand=True, padx=10, pady=2)

        self.current_a_gauge = GaugeWidget(right_frame, "Phase A", "A", -30, 30, decimals=2, fg_color="#1A1A1A")
        self.current_a_gauge.pack(fill="both", expand=True, padx=10, pady=2)
        
        self.current_b_gauge = GaugeWidget(right_frame, "Phase B", "A", -30, 30, decimals=2, fg_color="#1A1A1A")
        self.current_b_gauge.pack(fill="both", expand=True, padx=10, pady=2)
        
        self.current_c_gauge = GaugeWidget(right_frame, "Phase C", "A", -30, 30, decimals=2, fg_color="#1A1A1A")
        self.current_c_gauge.pack(fill="both", expand=True, padx=10, pady=2)
        
        # Bottom control section
        control_frame = ctk.CTkFrame(main_frame, fg_color="#1A1A1A", corner_radius=12)
        control_frame.grid(row=1, column=0, columnspan=3, sticky="ew", padx=5, pady=5)
        
        ctk.CTkLabel(control_frame, text="Control Panel", font=("Helvetica", 14, "bold"),
                    text_color="#FF9500").pack(pady=(15, 20), padx=15)
        
        control_content = ctk.CTkFrame(control_frame, fg_color="transparent")
        control_content.pack(fill="x", padx=20, pady=(0, 20))
        
        ctk.CTkLabel(control_content, text="Duty Cycle:", text_color="#CCCCCC").pack(side="left")
        
        self.duty_slider = ctk.CTkSlider(
            control_content, from_=0, to=100, number_of_steps=100,
            height=25, fg_color="#333333", progress_color="#FF9500"
        )
        self.duty_slider.pack(side="left", fill="x", expand=True, padx=(15, 20))
        
        self.duty_value_label = ctk.CTkLabel(control_content, text="0.0%", 
                                            text_color="#FF9500", font=("Courier New", 12, "bold"),
                                            width=40)
        self.duty_value_label.pack(side="left")
        
        self.duty_slider.configure(command=self.update_duty_display)
    
    def create_status_bar(self):
        """Create status bar at bottom"""
        status_frame = ctk.CTkFrame(self, fg_color="#1A1A1A", height=30)
        status_frame.grid(row=2, column=0, sticky="ew", padx=0, pady=0)
        status_frame.grid_propagate(False)
        
        self.status_label = ctk.CTkLabel(
            status_frame, text="Disconnected",
            font=("Helvetica", 10),
            text_color="#888888"
        )
        self.status_label.pack(side="left", padx=20, pady=5)
    
    def get_available_ports(self):
        """Get list of available COM ports"""
        ports = [port.device for port in serial.tools.list_ports.comports()]
        return ports if ports else ["No ports available"]
    
    def refresh_ports(self):
        """Refresh available COM ports"""
        ports = self.get_available_ports()
        self.com_menu.configure(values=ports)
        if ports:
            self.com_var.set(ports[0])
    
    def toggle_connection(self):
        """Toggle serial connection"""
        if self.serial_reader is None or not self.serial_reader.is_alive():
            self.connect()
        else:
            self.disconnect()
    
    def connect(self):
        """Establish serial connection"""
        port = self.com_var.get()
        if port == "No ports available":
            self.update_status("Error: No COM ports available", error=True)
            return
        
        try:
            self.serial_reader = SerialReader(port)
            self.serial_reader.data_callback = self.on_data_received
            self.serial_reader.error_callback = self.on_connection_error
            self.serial_reader.start()
            
            self.connect_btn.configure(text="🔌 Disconnect", fg_color="#FF4444", hover_color="#DD3333")
            self.status_dot.configure(text_color="#44FF44")
            self.update_status(f"Connected to {port} | Logging to {self.logger.filename}", error=False)
        except Exception as e:
            self.update_status(f"Connection error: {str(e)}", error=True)
    
    def disconnect(self):
        """Close serial connection"""
        if self.serial_reader:
            self.serial_reader.stop()
            self.serial_reader = None
        
        self.connect_btn.configure(text="🔌 Connect", fg_color="#FF9500", hover_color="#FF7700")
        self.status_dot.configure(text_color="#FF4444")
        self.update_status("Disconnected", error=False)
    
    def on_data_received(self, data):
        """Handle incoming data from motor controller"""
        
        # Log the raw data to CSV immediately
        self.logger.log_data(data)
        
        # Update motor gauges
        self.rpm_gauge.update_value(data['rpm'])
        self.duty_gauge.update_value(data['duty'])
        
        # Update voltage gauges (all three phases)
        self.voltage_main_gauge.update_value(data['voltage_main'] / 100.0)
        self.voltage_b_gauge.update_value(data['voltage_b'] / 100.0)
        self.voltage_c_gauge.update_value(data['voltage_c'] / 100.0)
        
        # Update current gauges directly (struct module already parsed the signs via 'h')
        self.current_main_gauge.update_value(data['current_main'] / 1000.0)
        self.current_a_gauge.update_value(data['current_a'] / 1000.0)
        self.current_b_gauge.update_value(data['current_b'] / 1000.0)
        self.current_c_gauge.update_value(data['current_c'] / 1000.0)
        
        # Update Hall state
        self.hall_indicator.update_state(data['state'])
        
        # Update history
        self.data_history['rpm'].append(data['rpm'])
        self.data_history['duty'].append(data['duty'])
        self.data_history['voltage_main'].append(data['voltage_main'])
    
    def on_connection_error(self, error):
        """Handle connection errors"""
        self.update_status(error, error=True)
    
    def update_duty_display(self, value):
        """Update duty cycle display format as float"""
        duty_val = float(value)
        self.duty_value_label.configure(text=f"{duty_val:.1f}%")
    
    def update_status(self, message, error=False):
        """Update status bar message"""
        color = "#FF6B6B" if error else "#44FF44"
        self.status_label.configure(text=message, text_color=color)


if __name__ == "__main__":
    app = MotorTelemetryDashboard()
    app.mainloop()