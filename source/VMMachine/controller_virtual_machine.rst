Virtual Machine - VirtualBox
===============================================

Overview
------------------------------------------------------------

This manual describes the installation and usage of the FAIRINO SimMachine virtual machine.

Operation Instructions
------------------------------------------------------------

Installing Virtual Machine Software
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

This manual uses VirtualBox as an example for illustration.

Search for the VirtualBox official website in a browser, or directly visit https://www.virtualbox.org/wiki/Downloads to download the installation package. After downloading, install it with the default configuration.

The version used in the demonstration of this manual: Version 7.1.12.

.. image:: controller_virtual_machine/001.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-1 VirtualBox Interface

Enabling the Virtual Machine
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Importing the Image
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

1. Download the virtual machine image FAIRINO_SimMachine.zip and extract it, for example, to the path: D:\FAIRINO_SimMachine.
2. Open the VirtualBox software, click the "Register" button, and in the pop-up window, for the virtual computer, select the .vbox format file in the FAIRINO_SimMachine folder under the extraction path, and click "Open". Path as shown in Figure 2-2.

.. image:: controller_virtual_machine/002.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-2 Selecting the Virtual Machine

.. note:: Note: If the .vbox format file is not found in the extracted folder, please refer to the section "Manually Creating a Virtual Machine" to import the image.

3. Select the FAIRINO_SimMachine virtual machine, click the "Start" button to open the virtual machine, as shown in Figure 2-3.

.. image:: controller_virtual_machine/003.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-3 Virtual Machine Interface

Accessing WebApp
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

**Method 1**: Access WebApp in Windows

1. Double-click the get_ip application on the desktop, and the virtual machine's IP address will automatically be displayed in the window.

.. image:: controller_virtual_machine/004.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-4 get_ip Interface

.. note:: Note: If retrieval fails, right-click the desktop to open "Open Terminal Here", enter ifconfig, and press Enter. As shown in the figure, the virtual machine's IP is "192.168.56.101".

.. image:: controller_virtual_machine/005.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-5 Terminal IP Retrieval Interface

2. After obtaining the IP, directly access the IP in the Windows browser, such as "192.168.56.101", to enter the WebApp.

.. image:: controller_virtual_machine/006.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-6 Accessing WebApp via Virtual Machine IP

**Method 2**: Direct Access in the Virtual Machine

Double-click the Web Browser application on the desktop, and the browser will automatically access and jump to the WebApp. If the hardware configuration of the computer or virtual machine is low and the screen stutters, it is recommended to use Method 1.

.. image:: controller_virtual_machine/007.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-7 Directly Accessing WebApp in the Virtual Machine

Manually Creating a Virtual Machine (Alternative Solution)
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

1. If the image has been successfully enabled and WebApp accessed through Section 2.2.1, this section can be ignored.

2. Open VirtualBox, click the "New" button, and the New Virtual Machine window will pop up.

Enter FAIRINO_SimMachine as the virtual machine name; select the image extraction path D:\FAIRINO_SimMachine as the folder; select "Not specified" for the virtual optical disc; select Linux as the type, Oracle Linux as the Subtype, and Oracle Linux (64-bit) as the version.

.. image:: controller_virtual_machine/008.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-8 New Virtual Machine Configuration

3. Enter the "Virtual Hard Disk" page, select "Use an existing virtual hard disk file", and click the "Browse" button.

.. image:: controller_virtual_machine/009.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-9 New Virtual Machine Configuration

4. In the virtual hard disk selection window, click the "Register" button, select the file with the .vmdk suffix under the extraction path, and click "Choose" after confirmation.

.. image:: controller_virtual_machine/010.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-10 New Virtual Machine Configuration

5. Click "Finish", the virtual machine is created, and return to the software main interface.
6. Select the newly created virtual machine, and in the settings bar on the right, set the display controller to "VBoxVGA" and the network to "Host-Only Network".

.. image:: controller_virtual_machine/011.png
   :width: 6in
   :align: center

.. centered:: Figure 1.2-11 Configuring Display Controller and Network

7. Click "Start" to run the FAIRINO SimMachine image.
8. After startup is complete, refer to Section 2.2.2 "Accessing WebApp" for usage.